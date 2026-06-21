/* SPDX-License-Identifier: GPL-2.0-or-later */
#include <helper/command.h>
#include <helper/log.h>
#include "oocd_capstone.h"

#if !HAVE_CAPSTONE
int oocd_cs_list_insn_types(struct command_invocation *cmd) {
	command_print(cmd, "Capstone library not present");
	return ERROR_NOT_IMPLEMENTED;
}
int oocd_cs_disassemble(struct command_invocation *cmd, struct target *target,
	uint64_t address, unsigned int count, const char *insn_set) {
	command_print(cmd, "Capstone library not present");
	return ERROR_NOT_IMPLEMENTED;
}
#endif
