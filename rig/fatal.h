/* A fatal error of MuJoCo prints its message and ends the process, unless mju_user_error takes the message. FENCE runs a call,
   and after a fatal error inside it runs the alternative instead; fatal_message then has the text. The bindings do the same
   for their own calls, with a handler per thread that MuJoCo asks first. rig/native.py passes the address of mju_user_error. */
#ifndef RIG_FATAL_H
#define RIG_FATAL_H
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>

typedef void (*Fatal)(const char *);
static Fatal *fatal_slot;                               /* &mju_user_error */
static _Thread_local jmp_buf *fatal_fence;
static _Thread_local char fatal_text[1024];

static void fatal_caught(const char *text) {
    snprintf(fatal_text, sizeof fatal_text, "%s", text);
    if (fatal_fence)
        longjmp(*fatal_fence, 1);
    fprintf(stderr, "ERROR: %s\n", text);               /* another thread, without a fence: what MuJoCo itself does */
    exit(EXIT_FAILURE);
}

void fatal_install(void *slot) { fatal_slot = slot; }
const char *fatal_message(void) { return fatal_text; }

#define FENCE(call, otherwise) do {                    \
        jmp_buf here, *outer = fatal_fence;            \
        Fatal old = *fatal_slot;                       \
        int fell = setjmp(here);                       \
        if (!fell) {                                   \
            fatal_fence = &here;                       \
            *fatal_slot = fatal_caught;                \
            call;                                      \
        }                                              \
        fatal_fence = outer;                           \
        *fatal_slot = old;                             \
        if (fell) {                                    \
            otherwise;                                 \
        }                                              \
    } while (0)
#endif
