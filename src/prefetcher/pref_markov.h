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
 * File         : pref_markov.h
 * Author       : HPS Research Group
 * Date         : 05/01/2008
 * Description  : 256 KB Budgeted PC-Localized Hybrid Address + Delta Markov Prefetcher
 *                with Attribution Feedback, Multi-Hop Lookahead, and Dedup Filtering
 ***************************************************************************************/
#ifndef __PREF_MARKOV_H__
#define __PREF_MARKOV_H__

#include "pref_common.h"

/* Hardware metadata bit-budget constants (combined across all active instances <= 256 KB). */
#define MARKOV_MAX_BUDGET_BITS (256ULL * 1024ULL * 8ULL)
#define MARKOV_LINE_BITS 42
#define MARKOV_LINE_MASK ((1ULL << MARKOV_LINE_BITS) - 1ULL)
#define MARKOV_ADDR_TAG_BITS 15
#define MARKOV_ADDR_TAG_MASK ((1U << MARKOV_ADDR_TAG_BITS) - 1U)
#define MARKOV_CONF_BITS 3
#define MARKOV_ADDR_LRU_BITS 3

#define MARKOV_PC_WAYS 4
#define MARKOV_PC_KEY_BITS 26
#define MARKOV_PC_KEY_MASK ((1U << MARKOV_PC_KEY_BITS) - 1U)
#define MARKOV_PC_TAG_BITS 16
#define MARKOV_PC_TAG_MASK ((1U << MARKOV_PC_TAG_BITS) - 1U)
#define MARKOV_DELTA_BITS 10

#define MARKOV_DELTA_WAYS 4
#define MARKOV_PAT_SIZE 512
#define MARKOV_PAT_TAG_BITS 16
#define MARKOV_PAT_TAG_MASK ((1U << MARKOV_PAT_TAG_BITS) - 1U)
#define MARKOV_FILTER_CYCLE_BITS 32

#define MARKOV_ADDR_ENTRY_BITS (1 + MARKOV_ADDR_TAG_BITS + MARKOV_LINE_BITS + MARKOV_CONF_BITS + MARKOV_ADDR_LRU_BITS)
#define MARKOV_PC_ENTRY_BITS (1 + MARKOV_PC_TAG_BITS + MARKOV_LINE_BITS + MARKOV_DELTA_BITS + 2)
#define MARKOV_DELTA_ENTRY_BITS (1 + MARKOV_PC_TAG_BITS + MARKOV_DELTA_BITS + MARKOV_DELTA_BITS + MARKOV_CONF_BITS + 2)
#define MARKOV_PAT_ENTRY_BITS (1 + 1 + 1 + MARKOV_PAT_TAG_BITS + MARKOV_PC_KEY_BITS + MARKOV_LINE_BITS)
#define MARKOV_FILTER_ENTRY_BITS (1 + MARKOV_LINE_BITS + MARKOV_FILTER_CYCLE_BITS)
#define MARKOV_SCALAR_STATE_BITS 128ULL

/* 64-bit Address-Markov slot: 1b valid + 15b tag + 42b next_line + 3b count + 3b lru. */
typedef struct Markov_Table_Entry_Struct {
  uns64 valid : 1;
  uns64 tag : MARKOV_ADDR_TAG_BITS;
  uns64 next_line : MARKOV_LINE_BITS;
  uns64 count : MARKOV_CONF_BITS;
  uns64 lru : MARKOV_ADDR_LRU_BITS;
} Markov_Table_Entry;

/* 71-bit PC History entry: 1b valid + 16b pc_tag + 42b last_line + 10b last_delta + 2b lru. */
typedef struct Markov_PC_Entry_Struct {
  Flag valid;
  uns16 pc_tag;
  Addr last_line;
  int16 last_delta;
  uns8 lru;
} Markov_PC_Entry;

/* 42-bit Delta-Markov entry: 1b valid + 16b pc_tag + 10b prev_delta + 10b next_delta + 3b conf + 2b lru. */
typedef struct Markov_Delta_Entry_Struct {
  Flag valid;
  uns16 pc_tag;
  int16 prev_delta;
  int16 next_delta;
  uns8 conf;
  uns8 lru;
} Markov_Delta_Entry;

/* 87-bit PAT entry: 3b flags + 16b target_tag + 26b pc_key + 42b union(trigger_line, prev/next_delta). */
typedef struct Markov_PAT_Entry_Struct {
  Flag valid;
  Flag used;
  Flag is_delta;
  uns16 target_tag;
  uns32 pc_key;
  Addr trigger_line;
  int16 prev_delta;
  int16 next_delta;
} Markov_PAT_Entry;

/* 75-bit Dedup filter entry: 1b valid + 42b line_idx + 32b cycle. */
typedef struct Markov_Filter_Entry_Struct {
  Flag valid;
  Addr line_idx;
  uns32 cycle;
} Markov_Filter_Entry;

typedef struct Pref_Markov_Struct {
  HWP_Info* hwp_info;
  Markov_Table_Entry** markov_table;
  Markov_PC_Entry* pc_table;
  Markov_Delta_Entry* delta_table;
  Markov_PAT_Entry* pat;
  Markov_Filter_Entry* filter;
  uns pc_num_sets;
  uns delta_num_sets;
  uns pat_size;
  uns filter_size;
  uns filter_head;
  Counter window_sent;
  Counter window_used;
  uns8 dyn_thresh_boost;
  uns dyn_degree;
  HWP_Type type;
} Pref_Markov;

typedef struct {
  Pref_Markov* markov_hwp_core_ul1;
  Pref_Markov* markov_hwp_core_umlc;
  Addr* last_miss_addr_core_ul1;
  Addr* last_miss_addr_core_umlc;
  Pref_Markov* markov_hwp_core_dcache;  // one instance per configured training level
  Addr* last_miss_addr_core_dcache;
} markov_prefetchers;

/*************************************************************/
/* HWP Interface */
void pref_markov_init(HWP* hwp);
void pref_markov_ul1_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);
void pref_markov_ul1_prefhit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);
void pref_markov_umlc_miss(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);
void pref_markov_umlc_hit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);
void pref_markov_umlc_prefhit(uns8 proc_id, Addr lineAddr, Addr loadPC, uns32 global_hist);
void pref_markov_dl0_miss(Addr lineAddr, Addr loadPC);
void pref_markov_dl0_hit(Addr lineAddr, Addr loadPC);
void pref_markov_dl0_pref_hit(Addr lineAddr, Addr loadPC);

/*************************************************************/
/* Internal functions */
void init_markov(HWP* hwp, Pref_Markov* markov_hwp_core, Addr* last_miss_addr_core);
void pref_markov_feedback_hit(Pref_Markov* markov_hwp, Addr lineAddr, uns32* out_pc_key);
void pref_markov_update_table(Pref_Markov* markov_hwp, Addr* last_miss_addr_core, uns8 proc_id, Addr current_addr,
                              uns32 pc_key, Flag true_miss, int32* out_cur_delta);
void pref_markov_send_prefetches(Pref_Markov* markov_hwp, uns8 proc_id, Addr miss_lineAddr, uns32 pc_key,
                                 int32 cur_delta);
/*************************************************************/

#endif /*  __PREF_MARKOV_H__*/
