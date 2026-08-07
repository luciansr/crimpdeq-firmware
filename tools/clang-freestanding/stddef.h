/* Freestanding <stddef.h>; see the note in stdint.h. */
#ifndef CRIMPDEQ_FREESTANDING_STDDEF_H
#define CRIMPDEQ_FREESTANDING_STDDEF_H
typedef unsigned int size_t;
typedef int          ptrdiff_t;
typedef unsigned int wchar_t;
typedef struct { long long __a; long double __b; } max_align_t;
#define NULL ((void *)0)
#define offsetof(type, member) __builtin_offsetof(type, member)
#endif
