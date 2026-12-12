#ifndef SB_ATOMIC_COMPAT_HPP
#define SB_ATOMIC_COMPAT_HPP
#include <atomic>
using atomic_int = std::atomic<int>;
using atomic_uint = std::atomic<unsigned>;
using atomic_llong = std::atomic<long long>;
#define atomic_load(p) ((p)->load())
#define atomic_store(p,v) ((p)->store(v))
#define atomic_fetch_add(p,v) ((p)->fetch_add(v))
#endif
