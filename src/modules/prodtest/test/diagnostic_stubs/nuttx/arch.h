#pragma once
#include <nuttx/config.h>
#include <stddef.h>
#ifdef CONFIG_STACK_COLORATION
struct tcb_s;
size_t up_check_tcbstack(struct tcb_s *tcb);
#endif
