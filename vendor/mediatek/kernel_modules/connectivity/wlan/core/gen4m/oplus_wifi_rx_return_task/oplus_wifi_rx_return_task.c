/******************************************************************************
** Copyright (C), 2019-2029, Oplus Mobile Comm Corp., Ltd
** File: oplus_wifi_rx_return_task.c
** Description: per-project control for CFG_SUPPORT_RETURN_TASK (RX RFB return)
** TAG: OPLUS_FEATURE_WIFI_RX_RETURN_TASK_BY_PROJECT
******************************************************************************/

#include "precomp.h"
#include "oplus_wifi_rx_return_task.h"

#ifdef OPLUS_FEATURE_WIFI_RX_RETURN_TASK_BY_PROJECT
#include <soc/oplus/system/oplus_project.h>

/* Init-time write once before IRQ; runtime read-only via READ_ONCE; do not toggle dynamically. */
static u_int8_t fgRxRfbReturnTaskEnabled = TRUE;

u_int8_t oplusIsRxRfbReturnTaskEnabled(void)
{
	return READ_ONCE(fgRxRfbReturnTaskEnabled);
}

void oplusInitRxRfbReturnTask(struct ADAPTER *prAdapter)
{
	const int disableRxReturnTaskProjects[] = {
		26871,
		26851,
	};
	int iProject;
	unsigned int i;
	u_int8_t fgEnabled = TRUE;

	if (!prAdapter)
		return;

	iProject = get_project();
	for (i = 0; i < ARRAY_SIZE(disableRxReturnTaskProjects); i++) {
		if (disableRxReturnTaskProjects[i] == iProject) {
			fgEnabled = FALSE;
			break;
		}
	}

	WRITE_ONCE(fgRxRfbReturnTaskEnabled, fgEnabled);

	DBGLOG(INIT, INFO, "RxRfbReturnTaskEnabled=%u project=%d\n",
	       READ_ONCE(fgRxRfbReturnTaskEnabled), iProject);
}

#endif /* OPLUS_FEATURE_WIFI_RX_RETURN_TASK_BY_PROJECT */
