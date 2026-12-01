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
 * File         : pref_stride.c
 * Author       : HPS Research Group
 * Date         : 1/23/2005
 * Description  : Stride Prefetcher - Based on load's PC address
 ***************************************************************************************/

#include "prefetcher//pref_stridepc.h"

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
#include "prefetcher//pref_stridepc.param.h"
#include "prefetcher/pref.param.h"

#include "libs/hash_lib.h"
#include "libs/list_lib.h"
#include "prefetcher/pref_common.h"

#include "op.h"
#include "statistics.h"

/*
   stride prefetcher : Stride prefetcher based on the original stride work -
   Essentially use the load's PC to index into a table of prefetch entries
*/

/*
 * This prefetcher is implemented in a unified way where all cores share the same prefetcher instance.
 * As a result, the proc_id received as a parameter is ignored.
 */

/**************************************************************************************/
/* Macros */
#define DEBUG(args...) _DEBUG(DEBUG_PREF_STRIDEPC, ##args)

stridepc_prefetchers stridepc_prefetche_array;

void pref_stridepc_init(HWP* hwp) {
  if (!pref_hwp_enabled(hwp))
    return;
  hwp->hwp_info->enabled = TRUE;

  // One instance per configured training level; each instance's destination
  // comes from its list entry (pref_{dcache,mlc,l1}_prefetchers).
  if (pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_DCACHE)) {
    HWP_Type dcache_dest = pref_hwp_instance_dest(hwp, PREF_TRAIN_LEVEL_DCACHE);
    stridepc_prefetche_array.stridepc_hwp_core_dcache = (Pref_StridePC*)calloc(NUM_CORES, sizeof(Pref_StridePC));
    for (uns i = 0; i < NUM_CORES; i++)
      stridepc_prefetche_array.stridepc_hwp_core_dcache[i].type = dcache_dest;
    init_stridepc(hwp, stridepc_prefetche_array.stridepc_hwp_core_dcache);
  }
  if (pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UMLC)) {
    HWP_Type umlc_dest = pref_hwp_instance_dest(hwp, PREF_TRAIN_LEVEL_UMLC);
    stridepc_prefetche_array.stridepc_hwp_core_umlc = (Pref_StridePC*)calloc(NUM_CORES, sizeof(Pref_StridePC));
    for (uns i = 0; i < NUM_CORES; i++)
      stridepc_prefetche_array.stridepc_hwp_core_umlc[i].type = umlc_dest;
    init_stridepc(hwp, stridepc_prefetche_array.stridepc_hwp_core_umlc);
  }
  if (pref_hwp_instance_enabled(hwp, PREF_TRAIN_LEVEL_UL1)) {
    HWP_Type ul1_dest = pref_hwp_instance_dest(hwp, PREF_TRAIN_LEVEL_UL1);
    stridepc_prefetche_array.stridepc_hwp_core_ul1 = (Pref_StridePC*)calloc(NUM_CORES, sizeof(Pref_StridePC));
    for (uns i = 0; i < NUM_CORES; i++)
      stridepc_prefetche_array.stridepc_hwp_core_ul1[i].type = ul1_dest;
    init_stridepc(hwp, stridepc_prefetche_array.stridepc_hwp_core_ul1);
  }
}

void init_stridepc(HWP* hwp, Pref_StridePC* stridepc_hwp_core) {
  uns8 proc_id;

  for (proc_id = 0; proc_id < NUM_CORES; proc_id++) {
    stridepc_hwp_core[proc_id].hwp_info = hwp->hwp_info;
    stridepc_hwp_core[proc_id].stride_table =
        (StridePC_Table_Entry*)calloc(PREF_STRIDEPC_TABLE_N, sizeof(StridePC_Table_Entry));
  }
}

void pref_stridepc_ul1_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  pref_stridepc_train(&stridepc_prefetche_array.stridepc_hwp_core_ul1[proc_id], proc_id, lineAddr, loadPC, TRUE);
}

void pref_stridepc_ul1_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  pref_stridepc_train(&stridepc_prefetche_array.stridepc_hwp_core_ul1[proc_id], proc_id, lineAddr, loadPC, FALSE);
}

void pref_stridepc_umlc_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  pref_stridepc_train(&stridepc_prefetche_array.stridepc_hwp_core_umlc[proc_id], proc_id, lineAddr, loadPC, TRUE);
}

void pref_stridepc_umlc_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  pref_stridepc_train(&stridepc_prefetche_array.stridepc_hwp_core_umlc[proc_id], proc_id, lineAddr, loadPC, FALSE);
}

#define STRIDEPC_NUM_WAYS 4

void pref_stridepc_feedback_hit(Pref_StridePC* stridepc_hwp, Addr loadPC) {
  if (loadPC == 0) return;
  uns num_sets = PREF_STRIDEPC_TABLE_N / STRIDEPC_NUM_WAYS;
  if (num_sets == 0) num_sets = 1;
  uns set = ((loadPC >> 2) ^ (loadPC >> 8)) % num_sets;
  StridePC_Table_Entry* set_entries = &stridepc_hwp->stride_table[set * STRIDEPC_NUM_WAYS];
  for (int ii = 0; ii < STRIDEPC_NUM_WAYS; ii++) {
    if (set_entries[ii].load_addr == loadPC && set_entries[ii].valid) {
      if (set_entries[ii].confidence < 3) {
        set_entries[ii].confidence++;
      }
      set_entries[ii].last_access = cycle_count;
      break;
    }
  }
}

void pref_stridepc_umlc_pref_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist) {
  pref_stridepc_feedback_hit(&stridepc_prefetche_array.stridepc_hwp_core_umlc[proc_id], loadPC);
}

/* Dcache (L1D) training: the dl0 dispatcher carries no proc_id. */
void pref_stridepc_dl0_hit(Addr lineAddr, Addr loadPC) {
  pref_stridepc_train(&stridepc_prefetche_array.stridepc_hwp_core_dcache[0], 0, lineAddr, loadPC, TRUE);
}

void pref_stridepc_dl0_miss(Addr lineAddr, Addr loadPC) {
  pref_stridepc_train(&stridepc_prefetche_array.stridepc_hwp_core_dcache[0], 0, lineAddr, loadPC, FALSE);
}

void pref_stridepc_dl0_pref_hit(Addr lineAddr, Addr loadPC) {
  pref_stridepc_feedback_hit(&stridepc_prefetche_array.stridepc_hwp_core_dcache[0], loadPC);
}

void pref_stridepc_train(Pref_StridePC* stridepc_hwp, uns8 proc_id, Addr lineAddr, Addr loadPC, Flag is_hit) {
  int ii;
  int idx = -1;

  Addr lineIndex = lineAddr >> LOG2(DCACHE_LINE_SIZE);
  StridePC_Table_Entry* entry = NULL;
  int stride;

  if (loadPC == 0) {
    return;  // no point hashing on a null address
  }

  uns num_sets = PREF_STRIDEPC_TABLE_N / STRIDEPC_NUM_WAYS;
  if (num_sets == 0) num_sets = 1;
  uns set = ((loadPC >> 2) ^ (loadPC >> 8)) % num_sets;
  StridePC_Table_Entry* set_entries = &stridepc_hwp->stride_table[set * STRIDEPC_NUM_WAYS];

  for (ii = 0; ii < STRIDEPC_NUM_WAYS; ii++) {
    if (set_entries[ii].load_addr == loadPC && set_entries[ii].valid) {
      idx = ii;
      break;
    }
  }
  if (idx == -1) {
    if (is_hit) {  // ONLY allocate on miss to avoid polluting table with hits
      return;
    }
    for (ii = 0; ii < STRIDEPC_NUM_WAYS; ii++) {
      if (!set_entries[ii].valid) {
        idx = ii;
        break;
      }
      if (idx == -1 || (set_entries[ii].last_access < set_entries[idx].last_access)) {
        idx = ii; // True LRU: evict oldest accessed entry
      }
    }
    set_entries[idx].trained = FALSE;
    set_entries[idx].valid = TRUE;
    set_entries[idx].confidence = 0;
    set_entries[idx].stride = 0;
    set_entries[idx].train_num = 0;
    set_entries[idx].pref_sent = 0;
    set_entries[idx].last_addr = (PREF_STRIDEPC_USELOADADDR ? lineAddr : lineIndex);
    set_entries[idx].load_addr = loadPC;
    set_entries[idx].last_access = cycle_count;
    return;
  }

  entry = &set_entries[idx];
  entry->last_access = cycle_count;
  stride = (PREF_STRIDEPC_USELOADADDR ? (lineAddr - entry->last_addr) : (lineIndex - entry->last_addr));

  // 1. Filter intra-line accesses (same cache line accessed again)
  if (stride == 0) {
    return;
  }

  // 2. Training and 2-bit confidence state update
  if (entry->stride != 0 && stride == entry->stride) {
    entry->train_num++;
    if (entry->train_num >= PREF_STRIDEPC_TRAINNUM) {
      entry->trained = TRUE;
      if (entry->confidence < 3) {
        entry->confidence++;
      }
    }
  } else {
    // Stride mismatch
    if (entry->confidence > 0) {
      entry->confidence--;
    } else {
      entry->trained = FALSE;
      entry->confidence = 0;
      entry->stride = stride;
      entry->train_num = 1;
    }
  }

  entry->last_addr = (PREF_STRIDEPC_USELOADADDR ? lineAddr : lineIndex);

  // 3. Issue prefetches strictly bounded relative to current demand address
  if (entry->trained && entry->confidence >= 2 && entry->stride != 0) {
    Addr curr_idx = (PREF_STRIDEPC_USELOADADDR ? lineAddr : lineIndex);
    uns pref_degree = (entry->confidence == 3) ? PREF_STRIDEPC_DEGREE : 1;
    uns max_dist = PREF_STRIDEPC_DISTANCE;
    if (pref_degree > max_dist) pref_degree = max_dist;

    Addr start_pref = curr_idx + (PREF_STRIDEPC_STARTDIS * entry->stride);
    for (ii = 0; ii < pref_degree; ii++) {
      Addr pref_index = start_pref + (ii * entry->stride);
      Addr line_to_pref = (PREF_STRIDEPC_USELOADADDR ? (pref_index >> LOG2(DCACHE_LINE_SIZE)) : pref_index);
      if (!pref_addto_dest_req_queue(proc_id, stridepc_hwp->type, line_to_pref, stridepc_hwp->hwp_info->id))
        break;
    }
  }
}
