#ifndef WASM_PTHREAD_SHIM_H
#define WASM_PTHREAD_SHIM_H

#include <sys/types.h>

/* Single-threaded WebAssembly stub for libde265 pthread calls.
 * libde265 runs synchronously with 0 worker threads in WASM. */
static inline int pthread_create(pthread_t* t, const void* attr, void* (*fn)(void*), void* arg) {
  (void)t; (void)attr; (void)fn; (void)arg;
  return -1;
}
static inline int pthread_join(pthread_t t, void** rv) { (void)t; (void)rv; return 0; }
static inline int pthread_mutex_init(pthread_mutex_t* m, const void* a) { (void)m; (void)a; return 0; }
static inline int pthread_mutex_destroy(pthread_mutex_t* m) { (void)m; return 0; }
static inline int pthread_mutex_lock(pthread_mutex_t* m) { (void)m; return 0; }
static inline int pthread_mutex_unlock(pthread_mutex_t* m) { (void)m; return 0; }
static inline int pthread_cond_init(pthread_cond_t* c, const void* a) { (void)c; (void)a; return 0; }
static inline int pthread_cond_destroy(pthread_cond_t* c) { (void)c; return 0; }
static inline int pthread_cond_broadcast(pthread_cond_t* c) { (void)c; return 0; }
static inline int pthread_cond_wait(pthread_cond_t* c, pthread_mutex_t* m) { (void)c; (void)m; return 0; }
static inline int pthread_cond_signal(pthread_cond_t* c) { (void)c; return 0; }

#endif
