#pragma once
#include <pthread.h>
typedef pthread_mutex_t BmSpinLock;
static inline void bm_spin_lock(BmSpinLock *l)   { pthread_mutex_lock(l); }
static inline void bm_spin_unlock(BmSpinLock *l) { pthread_mutex_unlock(l); }
