/* Copyright 2020 HPS/SAFARI Research Groups
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

/***************************************************************************************
 * File         : pref_markov.c
 * Author       : HPS Research Group
 * Date         : 05/01/2008
 * Description  : 256 KB Budgeted PC-Localized Hybrid Address + Delta Markov Prefetcher
 *                with Attribution Feedback, Multi-Hop Lookahead, and Dedup Filtering
 ***************************************************************************************/

#include "prefetcher/pref_markov.h"

#include "globals/assert.h"
#include "globals/global_defs.h"
#include "globals/global_types.h"
#include "globals/global_vars.h"
#include "globals/utils.h"

#include "debug/debug.param.h"
#include "debug/debug_macros.h"
#include "debug/debug_print.h"

#include "core.param.h"
#include "general.param.h"
#include "memory/memory.param.h"
#include "prefetcher/pref.param.h"
#include "prefetcher/pref_markov.param.h"

#include "libs/cache_lib.h"
#include "libs/hash_lib.h"
#include "libs/list_lib.h"
#include "memory/memory.h"
#include "prefetcher/l2l1pref.h"
#include "prefetcher/pref_common.h"

#include "dcache_stage.h"
#include "op.h"
#include "statistics.h"

/**************************************************************************************/
/*
 * This prefetcher is implemented in a per-core way, meaning each core has its own instance of the prefetcher.
 * The proc_id parameter indicates which core is using the prefetcher, allowing the function to maintain
 * separate contexts for each core.
 *
 * Combined hardware metadata storage across all active Markov instances is strictly
 * constrained to <= 256 KB (2,097,152 bits).
 */

#define DEBUG(proc_id, args...) _DEBUG(proc_id, DEBUG_PREF_MARKOV, ##args)

#define MARKOV_MAX_LOOKAHEAD 8
#define MARKOV_MAX_CANDS 16

markov_prefetchers markov_prefetchers_array;

static inline Addr markov_line_idx(Addr addr) {
  return (addr >> LOG2(DCACHE_LINE_SIZE)) & MARKOV_LINE_MASK;
}

static inline Flag markov_valid_input_addr(uns8 proc_id, Addr lineAddr) {
  return ((lineAddr >> 58) == proc_id) && (((lineAddr >> 48) & 0x3FFULL) == 0) &&
         ((lineAddr & ((1ULL << 48) - 1ULL)) != 0);
}

static inline Addr markov_reconstruct_queue_line(uns8 proc_id, Addr line42) {
  return (((Addr)proc_id) << (58 - LOG2(DCACHE_LINE_SIZE))) | (line42 & MARKOV_LINE_MASK);
}

static inline uns markov_table_idx(Addr line42) {
  return (unsigned)((line42 ^ (line42 >> 16)) % PREF_MARKOV_NUM_ENTRIES);
}

static inline uns16 markov_addr_tag(Addr line42) {
  uns64 folded = (line42 >> 11) ^ (line42 >> 26);
  return (uns16)(folded & MARKOV_ADDR_TAG_MASK);
}

static inline uns16 markov_pat_tag(Addr line42) {
  uns64 folded = (line42 >> 9) ^ (line42 >> 25);
  return (uns16)(folded & MARKOV_PAT_TAG_MASK);
}

static inline uns32 markov_pc_key(Addr loadPC) {
  if (loadPC == 0)
    return 0;
  uns64 h = (loadPC >> 2) ^ (loadPC >> 18) ^ (loadPC >> 34);
  uns32 key = (uns32)(h & MARKOV_PC_KEY_MASK);
  return key ? key : 1U;
}

static inline uns16 markov_pc_tag(uns32 pc_key) {
  return (uns16)((pc_key >> 10) & MARKOV_PC_TAG_MASK);
}

static inline uns markov_pc_set(const Pref_Markov* markov_hwp, uns32 pc_key) {
  return (uns)(pc_key % markov_hwp->pc_num_sets);
}

static inline uns markov_delta_set(const Pref_Markov* markov_hwp, uns32 pc_key, int16 prev_delta) {
  uns64 h = (uns64)pc_key ^ ((uns64)(uns32)(int32)prev_delta * 2654435761ULL);
  return (uns)(h % markov_hwp->delta_num_sets);
}

static uns64 markov_instance_metadata_bits(const Pref_Markov* m) {
  uns64 addr_bits = (uns64)PREF_MARKOV_NUM_ENTRIES * (uns64)PREF_MARKOV_NUM_NEXT_STATES * MARKOV_ADDR_ENTRY_BITS;
  uns64 pc_bits = (uns64)m->pc_num_sets * MARKOV_PC_WAYS * MARKOV_PC_ENTRY_BITS;
  uns64 delta_bits = (uns64)m->delta_num_sets * MARKOV_DELTA_WAYS * MARKOV_DELTA_ENTRY_BITS;
  uns64 pat_bits = (uns64)m->pat_size * MARKOV_PAT_ENTRY_BITS;
  uns64 filter_bits = (uns64)m->filter_size * MARKOV_FILTER_ENTRY_BITS;
  return addr_bits + pc_bits + delta_bits + pat_bits + filter_bits + MARKOV_SCALAR_STATE_BITS;
}

static void init_markov_level(HWP* hwp, Pref_Train_Level lvl, Pref_Markov** out_hwp, Addr** out_last,
                              uns64* total_bits) {
  if (!pref_hwp_instance_enabled(hwp, lvl))
    return;
  HWP_Type dest = pref_hwp_instance_dest(hwp, lvl);
  *out_hwp = (Pref_Markov*)calloc(NUM_CORES, sizeof(Pref_Markov));
  for (uns i = 0; i < NUM_CORES; i++)
    (*out_hwp)[i].type = dest;
  *out_last = (Addr*)calloc(NUM_CORES, sizeof(Addr));
  init_markov(hwp, *out_hwp, *out_last);
  for (uns i = 0; i < NUM_CORES; i++)
    *total_bits += markov_instance_metadata_bits(&(*out_hwp)[i]);
}

void pref_markov_init(HWP* hwp) {
  if (!pref_hwp_enabled(hwp))
    return;
  hwp->hwp_info->enabled = TRUE;

  ASSERTM(0, sizeof(Markov_Table_Entry) == 8, "Markov_Table_Entry must pack to 64 bits (got %zu bytes)\n",
          sizeof(Markov_Table_Entry));
  ASSERTM(0, PREF_MARKOV_NUM_NEXT_STATES <= (1U << MARKOV_ADDR_LRU_BITS),
          "PREF_MARKOV_NUM_NEXT_STATES (%u) exceeds %u-bit LRU field\n", PREF_MARKOV_NUM_NEXT_STATES,
          MARKOV_ADDR_LRU_BITS);
  ASSERTM(0, PREF_MARKOV_MAX_CONF <= ((1U << MARKOV_CONF_BITS) - 1U),
          "PREF_MARKOV_MAX_CONF (%u) exceeds %u-bit confidence field\n", PREF_MARKOV_MAX_CONF, MARKOV_CONF_BITS);
  ASSERTM(0, PREF_MARKOV_MAX_DELTA <= 256U, "PREF_MARKOV_MAX_DELTA (%u) exceeds 10-bit signed delta budget (256)\n",
          PREF_MARKOV_MAX_DELTA);

  uns64 total_bits = 0;
  init_markov_level(hwp, PREF_TRAIN_LEVEL_DCACHE, &markov_prefetchers_array.markov_hwp_core_dcache,
                    &markov_prefetchers_array.last_miss_addr_core_dcache, &total_bits);
  init_markov_level(hwp, PREF_TRAIN_LEVEL_UMLC, &markov_prefetchers_array.markov_hwp_core_umlc,
                    &markov_prefetchers_array.last_miss_addr_core_umlc, &total_bits);
  init_markov_level(hwp, PREF_TRAIN_LEVEL_UL1, &markov_prefetchers_array.markov_hwp_core_ul1,
                    &markov_prefetchers_array.last_miss_addr_core_ul1, &total_bits);

  ASSERTM(0, total_bits <= MARKOV_MAX_BUDGET_BITS,
          "Markov metadata budget exceeded: %llu bits (%.2f KB) > %llu bits (256.00 KB)\n",
          (unsigned long long)total_bits, (double)total_bits / (8.0 * 1024.0),
          (unsigned long long)MARKOV_MAX_BUDGET_BITS);
  DEBUG(0, "Markov initialized within 256 KB budget: %llu bits (%.2f KB)\n", (unsigned long long)total_bits,
        (double)total_bits / (8.0 * 1024.0));
}

void init_markov(HWP* hwp, Pref_Markov* markov_hwp_core, Addr* last_miss_addr_core) {
  for (uns proc_id = 0; proc_id < NUM_CORES; proc_id++) {
    last_miss_addr_core[proc_id] = 0;
    Pref_Markov* markov_hwp = &markov_hwp_core[proc_id];
    markov_hwp->hwp_info = hwp->hwp_info;

    markov_hwp->pc_num_sets = MAX2(1, PREF_MARKOV_PC_TABLE_N / MARKOV_PC_WAYS);
    markov_hwp->pc_table =
        (Markov_PC_Entry*)calloc(markov_hwp->pc_num_sets * MARKOV_PC_WAYS, sizeof(Markov_PC_Entry));

    markov_hwp->delta_num_sets = MAX2(1, PREF_MARKOV_DELTA_TABLE_N / MARKOV_DELTA_WAYS);
    markov_hwp->delta_table =
        (Markov_Delta_Entry*)calloc(markov_hwp->delta_num_sets * MARKOV_DELTA_WAYS, sizeof(Markov_Delta_Entry));

    markov_hwp->pat_size = MARKOV_PAT_SIZE;
    markov_hwp->pat = (Markov_PAT_Entry*)calloc(markov_hwp->pat_size, sizeof(Markov_PAT_Entry));

    markov_hwp->filter_size = MAX2(1, PREF_MARKOV_FILTER_SIZE);
    markov_hwp->filter = (Markov_Filter_Entry*)calloc(markov_hwp->filter_size, sizeof(Markov_Filter_Entry));
    markov_hwp->filter_head = 0;

    markov_hwp->window_sent = 0;
    markov_hwp->window_used = 0;
    markov_hwp->dyn_thresh_boost = 0;
    markov_hwp->dyn_degree = PREF_MARKOV_DEGREE;

    markov_hwp->markov_table = (Markov_Table_Entry**)calloc(PREF_MARKOV_NUM_ENTRIES, sizeof(Markov_Table_Entry*));
    for (uns ii = 0; ii < PREF_MARKOV_NUM_ENTRIES; ii++) {
      markov_hwp->markov_table[ii] =
          (Markov_Table_Entry*)calloc(PREF_MARKOV_NUM_NEXT_STATES, sizeof(Markov_Table_Entry));
    }
  }
}

static inline void markov_addr_touch_lru(Markov_Table_Entry* row, uns num_ways, uns hit_way) {
  uns old_lru = row[hit_way].valid ? (uns)row[hit_way].lru : 0U;
  for (uns k = 0; k < num_ways; k++) {
    if (k != hit_way && row[k].valid && (uns)row[k].lru > old_lru) {
      row[k].lru--;
    }
  }
  row[hit_way].lru = num_ways - 1U;
}

static inline void markov_pc_touch_lru(Markov_PC_Entry* ways, uns hit_way) {
  uns8 old_lru = ways[hit_way].valid ? ways[hit_way].lru : 0;
  for (uns k = 0; k < MARKOV_PC_WAYS; k++) {
    if (k != hit_way && ways[k].valid && ways[k].lru > old_lru) {
      ways[k].lru--;
    }
  }
  ways[hit_way].lru = MARKOV_PC_WAYS - 1;
}

static inline void markov_delta_touch_lru(Markov_Delta_Entry* ways, uns hit_way) {
  uns8 old_lru = ways[hit_way].valid ? ways[hit_way].lru : 0;
  for (uns k = 0; k < MARKOV_DELTA_WAYS; k++) {
    if (k != hit_way && ways[k].valid && ways[k].lru > old_lru) {
      ways[k].lru--;
    }
  }
  ways[hit_way].lru = MARKOV_DELTA_WAYS - 1;
}

/* Looks up a PC entry in the 4-way set-associative PC table; allocates with 2-bit LRU if absent. */
static Markov_PC_Entry* markov_pc_lookup_or_alloc(Pref_Markov* markov_hwp, uns32 pc_key, Flag* is_new) {
  uns set = markov_pc_set(markov_hwp, pc_key);
  uns16 pc_tag = markov_pc_tag(pc_key);
  Markov_PC_Entry* ways = &markov_hwp->pc_table[set * MARKOV_PC_WAYS];
  uns victim = 0;

  for (uns ii = 0; ii < MARKOV_PC_WAYS; ii++) {
    if (ways[ii].valid && ways[ii].pc_tag == pc_tag) {
      *is_new = FALSE;
      return &ways[ii];
    }
    if (!ways[ii].valid) {
      victim = ii;
      break;
    }
    if (ways[ii].lru < ways[victim].lru) {
      victim = ii;
    }
  }

  *is_new = TRUE;
  ways[victim].valid = FALSE;
  markov_pc_touch_lru(ways, victim);
  ways[victim].valid = TRUE;
  ways[victim].pc_tag = pc_tag;
  ways[victim].last_line = 0;
  ways[victim].last_delta = 0;
  return &ways[victim];
}

/* Updates (prev_line -> next_line) in the Address-Markov table; if allocate is FALSE, only reinforces hits. */
static void markov_addr_update(Pref_Markov* markov_hwp, Addr prev_line, Addr next_line, Flag allocate) {
  prev_line &= MARKOV_LINE_MASK;
  next_line &= MARKOV_LINE_MASK;
  if (!prev_line || !next_line || prev_line == next_line)
    return;

  unsigned table_index = markov_table_idx(prev_line);
  uns16 tag = markov_addr_tag(prev_line);
  Markov_Table_Entry* row = markov_hwp->markov_table[table_index];
  uns cap = MIN2(PREF_MARKOV_MAX_CONF, (1U << MARKOV_CONF_BITS) - 1U);
  uns ii = 0;
  Flag new_entry = FALSE;
  Markov_Table_Entry temp = {0};

  for (ii = 0; ii < PREF_MARKOV_NUM_NEXT_STATES; ii++) {
    if (row[ii].valid) {
      if (row[ii].tag == tag && row[ii].next_line == next_line) {
        if (row[ii].count < cap)
          row[ii].count++;
        markov_addr_touch_lru(row, PREF_MARKOV_NUM_NEXT_STATES, ii);
        temp = row[ii];
        break;
      }
    } else {
      new_entry = TRUE;
      break;
    }
  }

  if (!allocate && (ii == PREF_MARKOV_NUM_NEXT_STATES || new_entry))
    return;

  if (PREF_MARKOV_TABLE_UPDATE_POLICY == 2) {
    if (ii < PREF_MARKOV_NUM_NEXT_STATES && new_entry) {
      row[ii].valid = FALSE;
      markov_addr_touch_lru(row, PREF_MARKOV_NUM_NEXT_STATES, ii);
      row[ii].valid = TRUE;
      row[ii].tag = tag;
      row[ii].next_line = next_line;
      row[ii].count = 1;
    } else if (ii == PREF_MARKOV_NUM_NEXT_STATES) {
      // Victim is lowest-confidence entry (oldest 3-bit lru breaks ties); age high-conf victims before eviction.
      uns victim = 0;
      for (uns k = 1; k < PREF_MARKOV_NUM_NEXT_STATES; k++) {
        if (row[k].count < row[victim].count || (row[k].count == row[victim].count && row[k].lru < row[victim].lru)) {
          victim = k;
        }
      }
      if (row[victim].count > 1) {
        row[victim].count--;
      } else {
        row[victim].valid = FALSE;
        markov_addr_touch_lru(row, PREF_MARKOV_NUM_NEXT_STATES, victim);
        row[victim].valid = TRUE;
        row[victim].tag = tag;
        row[victim].next_line = next_line;
        row[victim].count = 1;
      }
    }
    return;
  }

  if (ii == PREF_MARKOV_NUM_NEXT_STATES) {
    new_entry = TRUE;
    ii--;
  }

  if (PREF_MARKOV_TABLE_UPDATE_POLICY == 0) {  // LRU
    for (; ii > 0; ii--)
      row[ii] = row[ii - 1];
    if (new_entry) {
      row[0].valid = TRUE;
      row[0].tag = tag;
      row[0].next_line = next_line;
      row[0].count = 1;
      row[0].lru = PREF_MARKOV_NUM_NEXT_STATES - 1;
    } else {
      row[0] = temp;
    }
  } else if (PREF_MARKOV_TABLE_UPDATE_POLICY == 1) {  // LFU
    if (new_entry) {
      row[ii].valid = TRUE;
      row[ii].tag = tag;
      row[ii].next_line = next_line;
      row[ii].count = 1;
      row[ii].lru = PREF_MARKOV_NUM_NEXT_STATES - 1;
    } else {
      for (; ii > 0; ii--) {
        if (row[ii].count > row[ii - 1].count) {
          temp = row[ii];
          row[ii] = row[ii - 1];
          row[ii - 1] = temp;
        } else {
          break;
        }
      }
    }
  }
}

/* Updates (pc_key, prev_delta -> next_delta) in the 4-way Delta-Markov table. */
static void markov_delta_update(Pref_Markov* markov_hwp, uns32 pc_key, int16 prev_delta, int16 next_delta,
                                Flag allocate) {
  uns set = markov_delta_set(markov_hwp, pc_key, prev_delta);
  uns16 pc_tag = markov_pc_tag(pc_key);
  Markov_Delta_Entry* ways = &markov_hwp->delta_table[set * MARKOV_DELTA_WAYS];
  uns victim = 0;

  for (uns ii = 0; ii < MARKOV_DELTA_WAYS; ii++) {
    if (ways[ii].valid && ways[ii].pc_tag == pc_tag && ways[ii].prev_delta == prev_delta &&
        ways[ii].next_delta == next_delta) {
      if (ways[ii].conf < PREF_MARKOV_MAX_CONF)
        ways[ii].conf++;
      markov_delta_touch_lru(ways, ii);
      return;
    }
    if (!ways[ii].valid) {
      victim = ii;
      if (!allocate)
        return;
      ways[victim].valid = FALSE;
      markov_delta_touch_lru(ways, victim);
      ways[victim].valid = TRUE;
      ways[victim].pc_tag = pc_tag;
      ways[victim].prev_delta = prev_delta;
      ways[victim].next_delta = next_delta;
      ways[victim].conf = 1;
      return;
    }
    if (ways[ii].conf < ways[victim].conf ||
        (ways[ii].conf == ways[victim].conf && ways[ii].lru < ways[victim].lru)) {
      victim = ii;
    }
  }

  if (!allocate)
    return;

  if (ways[victim].conf > 1) {
    ways[victim].conf--;
  } else {
    ways[victim].valid = FALSE;
    markov_delta_touch_lru(ways, victim);
    ways[victim].valid = TRUE;
    ways[victim].pc_tag = pc_tag;
    ways[victim].prev_delta = prev_delta;
    ways[victim].next_delta = next_delta;
    ways[victim].conf = 1;
  }
}

/* Reinforces the specific transition recorded in the Prefetch Attribution Table on a prefetch hit. */
void pref_markov_feedback_hit(Pref_Markov* markov_hwp, Addr lineAddr, uns32* out_pc_key) {
  Addr target_line = markov_line_idx(lineAddr);
  uns16 target_tag = markov_pat_tag(target_line);
  Markov_PAT_Entry* pat = &markov_hwp->pat[target_line % markov_hwp->pat_size];

  if (!pat->valid || pat->target_tag != target_tag)
    return;

  if (out_pc_key && *out_pc_key == 0 && pat->pc_key != 0)
    *out_pc_key = pat->pc_key;

  if (pat->used)
    return;

  pat->used = TRUE;
  markov_hwp->window_used++;

  if (!pat->is_delta) {
    markov_addr_update(markov_hwp, pat->trigger_line, target_line, FALSE);
  } else if (pat->pc_key != 0) {
    markov_delta_update(markov_hwp, pat->pc_key, pat->prev_delta, pat->next_delta, FALSE);
  }
}

static void pref_markov_handle_pref_hit(Pref_Markov* markov_hwp, Addr* last_miss_addr_core, uns8 proc_id, Addr lineAddr,
                                        Addr loadPC) {
  if (!markov_valid_input_addr(proc_id, lineAddr))
    return;
  int32 cur_delta = 0;
  uns32 pc_key = markov_pc_key(loadPC);
  pref_markov_feedback_hit(markov_hwp, lineAddr, &pc_key);
  if (PREF_MARKOV_UPDATE_ON_PREF_HIT) {
    pref_markov_update_table(markov_hwp, last_miss_addr_core, proc_id, lineAddr, pc_key, FALSE, &cur_delta);
  }
  if (PREF_MARKOV_SEND_ON_PREF_HIT) {
    pref_markov_send_prefetches(markov_hwp, proc_id, lineAddr, pc_key, cur_delta);
  }
}

static void pref_markov_handle_miss(Pref_Markov* markov_hwp, Addr* last_miss_addr_core, uns8 proc_id, Addr lineAddr,
                                    Addr loadPC) {
  if (!markov_valid_input_addr(proc_id, lineAddr))
    return;
  int32 cur_delta = 0;
  uns32 pc_key = markov_pc_key(loadPC);
  pref_markov_update_table(markov_hwp, last_miss_addr_core, proc_id, lineAddr, pc_key, TRUE, &cur_delta);
  pref_markov_send_prefetches(markov_hwp, proc_id, lineAddr, pc_key, cur_delta);
}

static void pref_markov_handle_hit(Pref_Markov* markov_hwp, Addr* last_miss_addr_core, uns8 proc_id, Addr lineAddr,
                                   Addr loadPC) {
  if (!markov_valid_input_addr(proc_id, lineAddr))
    return;
  if (PREF_MARKOV_TRAIN_ON_HIT) {
    int32 unused_delta = 0;
    uns32 pc_key = markov_pc_key(loadPC);
    pref_markov_update_table(markov_hwp, last_miss_addr_core, proc_id, lineAddr, pc_key, FALSE, &unused_delta);
  }
}

void pref_markov_ul1_prefhit(uns8 proc_id, Addr lineAddr, Addr load_PC, uns32 global_hist) {
  pref_markov_handle_pref_hit(&markov_prefetchers_array.markov_hwp_core_ul1[proc_id],
                              markov_prefetchers_array.last_miss_addr_core_ul1, proc_id, lineAddr, load_PC);
}

void pref_markov_ul1_miss(uns8 proc_id, Addr lineAddr, Addr load_PC, uns32 global_hist) {
  pref_markov_handle_miss(&markov_prefetchers_array.markov_hwp_core_ul1[proc_id],
                          markov_prefetchers_array.last_miss_addr_core_ul1, proc_id, lineAddr, load_PC);
}

void pref_markov_umlc_prefhit(uns8 proc_id, Addr lineAddr, Addr load_PC, uns32 global_hist) {
  pref_markov_handle_pref_hit(&markov_prefetchers_array.markov_hwp_core_umlc[proc_id],
                              markov_prefetchers_array.last_miss_addr_core_umlc, proc_id, lineAddr, load_PC);
}

void pref_markov_umlc_hit(uns8 proc_id, Addr lineAddr, Addr load_PC, uns32 global_hist) {
  pref_markov_handle_hit(&markov_prefetchers_array.markov_hwp_core_umlc[proc_id],
                         markov_prefetchers_array.last_miss_addr_core_umlc, proc_id, lineAddr, load_PC);
}

void pref_markov_umlc_miss(uns8 proc_id, Addr lineAddr, Addr load_PC, uns32 global_hist) {
  pref_markov_handle_miss(&markov_prefetchers_array.markov_hwp_core_umlc[proc_id],
                          markov_prefetchers_array.last_miss_addr_core_umlc, proc_id, lineAddr, load_PC);
}

/* Dcache (L1D) training: the dl0 dispatcher carries no proc_id. */
void pref_markov_dl0_hit(Addr lineAddr, Addr loadPC) {
  pref_markov_handle_hit(&markov_prefetchers_array.markov_hwp_core_dcache[0],
                         markov_prefetchers_array.last_miss_addr_core_dcache, 0, lineAddr, loadPC);
}

void pref_markov_dl0_miss(Addr lineAddr, Addr loadPC) {
  pref_markov_handle_miss(&markov_prefetchers_array.markov_hwp_core_dcache[0],
                          markov_prefetchers_array.last_miss_addr_core_dcache, 0, lineAddr, loadPC);
}

void pref_markov_dl0_pref_hit(Addr lineAddr, Addr loadPC) {
  pref_markov_handle_pref_hit(&markov_prefetchers_array.markov_hwp_core_dcache[0],
                              markov_prefetchers_array.last_miss_addr_core_dcache, 0, lineAddr, loadPC);
}

void pref_markov_update_table(Pref_Markov* markov_hwp, Addr* last_miss_addr_core, uns8 proc_id, Addr current_addr,
                              uns32 pc_key, Flag true_miss, int32* out_cur_delta) {
  Addr last_miss_line = 0;
  Addr curr_line = markov_line_idx(current_addr);
  if (out_cur_delta)
    *out_cur_delta = 0;

  if (PREF_MARKOV_PC_HISTORY_ON && pc_key != 0) {
    Flag is_new = FALSE;
    Markov_PC_Entry* pc_entry = markov_pc_lookup_or_alloc(markov_hwp, pc_key, &is_new);
    uns set = markov_pc_set(markov_hwp, pc_key);
    Markov_PC_Entry* ways = &markov_hwp->pc_table[set * MARKOV_PC_WAYS];
    uns way_idx = (uns)(pc_entry - ways);

    if (!is_new && pc_entry->last_line != 0) {
      if (pc_entry->last_line == curr_line) {
        if (out_cur_delta)
          *out_cur_delta = pc_entry->last_delta;
        markov_pc_touch_lru(ways, way_idx);
        return;
      }
      last_miss_line = pc_entry->last_line;
      int64 delta = (int64)curr_line - (int64)pc_entry->last_line;
      int64 abs_delta = delta < 0 ? -delta : delta;
      if (PREF_MARKOV_DELTA_ON && abs_delta > 0 && abs_delta <= (int64)PREF_MARKOV_MAX_DELTA) {
        markov_delta_update(markov_hwp, pc_key, pc_entry->last_delta, (int16)delta, TRUE);
        pc_entry->last_delta = (int16)delta;
      } else {
        pc_entry->last_delta = 0;
      }
    }
    pc_entry->last_line = curr_line;
    markov_pc_touch_lru(ways, way_idx);
    if (out_cur_delta)
      *out_cur_delta = pc_entry->last_delta;

    // Keep global last_miss_line updated for fallback paths where loadPC is unavailable.
    if (true_miss || PREF_MARKOV_UPDATE_ON_PREF_HIT)
      last_miss_addr_core[proc_id] = curr_line;
  } else {
    last_miss_line = last_miss_addr_core[proc_id];
    if (true_miss || PREF_MARKOV_UPDATE_ON_PREF_HIT)
      last_miss_addr_core[proc_id] = curr_line;
  }

  if (!last_miss_line || last_miss_line == curr_line)
    return;

  markov_addr_update(markov_hwp, last_miss_line, curr_line, TRUE);
}

static Flag markov_filter_contains(const Pref_Markov* markov_hwp, Addr line42) {
  uns32 now = (uns32)cycle_count;
  for (uns ii = 0; ii < markov_hwp->filter_size; ii++) {
    const Markov_Filter_Entry* e = &markov_hwp->filter[ii];
    if (e->valid && e->line_idx == line42 && (uns32)(now - e->cycle) < PREF_MARKOV_FILTER_WINDOW)
      return TRUE;
  }
  return FALSE;
}

static void markov_filter_record(Pref_Markov* markov_hwp, Addr line42) {
  Markov_Filter_Entry* e = &markov_hwp->filter[markov_hwp->filter_head];
  e->valid = TRUE;
  e->line_idx = line42;
  e->cycle = (uns32)cycle_count;
  markov_hwp->filter_head = (markov_hwp->filter_head + 1) % markov_hwp->filter_size;
}

static void markov_eval_feedback_window(Pref_Markov* markov_hwp) {
  if (!PREF_MARKOV_ADAPTIVE_THRESH || markov_hwp->window_sent < PREF_MARKOV_FB_WINDOW)
    return;

  Counter acc_pct = (markov_hwp->window_used * 100) / markov_hwp->window_sent;
  if (acc_pct < 15) {
    if (markov_hwp->dyn_thresh_boost < 2)
      markov_hwp->dyn_thresh_boost++;
    markov_hwp->dyn_degree = 1;
  } else if (acc_pct < 25) {
    if (markov_hwp->dyn_thresh_boost < 1)
      markov_hwp->dyn_thresh_boost++;
    markov_hwp->dyn_degree = MAX2(1, PREF_MARKOV_DEGREE / 2);
  } else if (acc_pct >= 45) {
    if (markov_hwp->dyn_thresh_boost > 0)
      markov_hwp->dyn_thresh_boost--;
    markov_hwp->dyn_degree = PREF_MARKOV_DEGREE;
  }

  markov_hwp->window_sent = 0;
  markov_hwp->window_used = 0;
}

/* Deduplicates, enqueues a prefetch candidate, and records attribution metadata. */
static Flag markov_queue_candidate(Pref_Markov* markov_hwp, uns8 proc_id, Addr target_line42, Addr trigger_line42,
                                   uns32 pc_key, Flag is_delta, int16 prev_delta, int16 next_delta, Flag* skipped_dup) {
  *skipped_dup = FALSE;
  target_line42 &= MARKOV_LINE_MASK;
  if (target_line42 == 0)
    return FALSE;

  if (markov_filter_contains(markov_hwp, target_line42)) {
    *skipped_dup = TRUE;
    return FALSE;
  }

  Addr queue_line = markov_reconstruct_queue_line(proc_id, target_line42);
  if (!pref_addto_dest_req_queue(proc_id, markov_hwp->type, queue_line, markov_hwp->hwp_info->id))
    return FALSE;

  markov_filter_record(markov_hwp, target_line42);

  Markov_PAT_Entry* pat = &markov_hwp->pat[target_line42 % markov_hwp->pat_size];
  pat->valid = TRUE;
  pat->used = FALSE;
  pat->is_delta = is_delta;
  pat->target_tag = markov_pat_tag(target_line42);
  pat->pc_key = pc_key & MARKOV_PC_KEY_MASK;
  pat->trigger_line = trigger_line42 & MARKOV_LINE_MASK;
  pat->prev_delta = prev_delta;
  pat->next_delta = next_delta;

  markov_hwp->window_sent++;
  markov_eval_feedback_window(markov_hwp);
  return TRUE;
}

/* Collects matching Address-Markov entries >= thresh, sorted descending by (count, lru). */
static uns markov_addr_collect_sorted(const Pref_Markov* markov_hwp, Addr state_line42, uns thresh,
                                      Markov_Table_Entry* out, uns max_out) {
  unsigned table_index = markov_table_idx(state_line42);
  uns16 tag = markov_addr_tag(state_line42);
  const Markov_Table_Entry* row = markov_hwp->markov_table[table_index];
  uns n = 0;

  for (uns ii = 0; ii < PREF_MARKOV_NUM_NEXT_STATES; ii++) {
    if (!row[ii].valid)
      continue;
    if (row[ii].tag == tag && row[ii].count >= thresh) {
      if (n < max_out)
        out[n++] = row[ii];
    }
  }

  for (uns i = 1; i < n; i++) {
    Markov_Table_Entry key = out[i];
    int j = (int)i - 1;
    while (j >= 0 &&
           (out[j].count < key.count || (out[j].count == key.count && out[j].lru < key.lru))) {
      out[j + 1] = out[j];
      j--;
    }
    out[j + 1] = key;
  }
  return n;
}

static Flag markov_delta_best_next(const Pref_Markov* markov_hwp, uns32 pc_key, int16 prev_delta, uns thresh,
                                   int16* out_next_delta) {
  uns set = markov_delta_set(markov_hwp, pc_key, prev_delta);
  uns16 pc_tag = markov_pc_tag(pc_key);
  const Markov_Delta_Entry* ways = &markov_hwp->delta_table[set * MARKOV_DELTA_WAYS];
  const Markov_Delta_Entry* best = NULL;

  for (uns ii = 0; ii < MARKOV_DELTA_WAYS; ii++) {
    if (!ways[ii].valid || ways[ii].pc_tag != pc_tag || ways[ii].prev_delta != prev_delta || ways[ii].conf < thresh)
      continue;
    if (!best || ways[ii].conf > best->conf || (ways[ii].conf == best->conf && ways[ii].lru > best->lru)) {
      best = &ways[ii];
    }
  }

  if (!best)
    return FALSE;
  *out_next_delta = best->next_delta;
  return TRUE;
}

void pref_markov_send_prefetches(Pref_Markov* markov_hwp, uns8 proc_id, Addr miss_lineAddr, uns32 pc_key,
                                 int32 cur_delta) {
  uns eff_thresh = PREF_MARKOV_SEND_THRESHOLD + markov_hwp->dyn_thresh_boost;
  uns eff_degree = markov_hwp->dyn_degree;
  uns addr_sent = 0;
  Flag skipped_dup = FALSE;
  Addr trigger_line = markov_line_idx(miss_lineAddr);

  // Phase 1: Address-Markov (ranked by confidence) + multi-hop chain lookahead.
  Markov_Table_Entry cands[MARKOV_MAX_CANDS];
  uns max_cands = MIN2(PREF_MARKOV_NUM_NEXT_STATES, MARKOV_MAX_CANDS);
  uns num_cands = markov_addr_collect_sorted(markov_hwp, trigger_line, eff_thresh, cands, max_cands);

  if (num_cands > 0 && eff_degree > 0) {
    Addr top_line = cands[0].next_line;
    if (markov_queue_candidate(markov_hwp, proc_id, top_line, trigger_line, pc_key, FALSE, 0, 0, &skipped_dup)) {
      addr_sent++;
    }

    // Multi-hop lookahead along the primary Markov chain to improve timeliness.
    uns max_hops = MIN2(PREF_MARKOV_LOOKAHEAD, MARKOV_MAX_LOOKAHEAD);
    Addr visited[MARKOV_MAX_LOOKAHEAD + 1];
    visited[0] = trigger_line;
    visited[1] = top_line;
    Addr cur_state = top_line;
    uns lookahead_thresh = MAX2(eff_thresh + 1, PREF_MARKOV_LOOKAHEAD_CONF);

    for (uns hop = 2; hop <= max_hops && addr_sent < eff_degree; hop++) {
      Markov_Table_Entry next_cand;
      if (markov_addr_collect_sorted(markov_hwp, cur_state, lookahead_thresh, &next_cand, 1) == 0)
        break;
      Flag seen = FALSE;
      for (uns v = 0; v < hop; v++) {
        if (visited[v] == next_cand.next_line) {
          seen = TRUE;
          break;
        }
      }
      if (seen)
        break;

      visited[hop] = next_cand.next_line;
      if (markov_queue_candidate(markov_hwp, proc_id, next_cand.next_line, cur_state, pc_key, FALSE, 0, 0,
                                 &skipped_dup)) {
        addr_sent++;
      } else if (!skipped_dup) {
        break;
      }
      cur_state = next_cand.next_line;
    }

    // Sibling pruning: only issue secondary hop-1 candidates if they remain high confidence relative to top.
    for (uns k = 1; k < num_cands && addr_sent < eff_degree; k++) {
      if (cands[k].count < eff_thresh + 1 || cands[k].count * 2 < cands[0].count)
        break;
      if (markov_queue_candidate(markov_hwp, proc_id, cands[k].next_line, trigger_line, pc_key, FALSE, 0, 0,
                                 &skipped_dup))
        addr_sent++;
    }
  }

  // Phase 2: PC-localized Delta-Markov fallback for streaming/strided/periodic-delta misses on unseen addresses.
  if (PREF_MARKOV_DELTA_ON && pc_key != 0 && num_cands == 0) {
    uns delta_thresh = PREF_MARKOV_DELTA_THRESH + markov_hwp->dyn_thresh_boost;
    uns delta_budget = (markov_hwp->dyn_thresh_boost >= 2) ? 1 : PREF_MARKOV_DELTA_DEGREE;
    Addr pred_line = trigger_line;
    int16 walk_delta = (int16)cur_delta;

    for (uns step = 0; step < delta_budget; step++) {
      int16 next_delta = 0;
      if (!markov_delta_best_next(markov_hwp, pc_key, walk_delta, delta_thresh, &next_delta))
        break;
      int64 next_line_s = (int64)pred_line + (int64)next_delta;
      if (next_line_s <= 0 || next_line_s > (int64)MARKOV_LINE_MASK)
        break;
      Addr next_line = (Addr)next_line_s;
      if (!markov_queue_candidate(markov_hwp, proc_id, next_line, pred_line, pc_key, TRUE, walk_delta, next_delta,
                                  &skipped_dup)) {
        if (!skipped_dup)
          break;
      }
      pred_line = next_line;
      walk_delta = next_delta;
    }
  }
}
