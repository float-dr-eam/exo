#pragma once
#include <assert.h>
extern int critical_depth, critical_entries;
inline void core_util_critical_section_enter() { ++critical_depth; ++critical_entries; }
inline void core_util_critical_section_exit() { assert(critical_depth > 0); --critical_depth; }
