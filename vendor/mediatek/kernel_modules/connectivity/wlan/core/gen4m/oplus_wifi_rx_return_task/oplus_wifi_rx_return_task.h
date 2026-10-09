/******************************************************************************
** Copyright (C), 2019-2029, Oplus Mobile Comm Corp., Ltd
** File: oplus_wifi_rx_return_task.h
** Description: per-project control for CFG_SUPPORT_RETURN_TASK (RX RFB return)
** TAG: OPLUS_FEATURE_WIFI_RX_RETURN_TASK_BY_PROJECT
******************************************************************************/

#ifndef _OPLUS_WIFI_RX_RETURN_TASK_H
#define _OPLUS_WIFI_RX_RETURN_TASK_H

#include "gl_typedef.h"

struct ADAPTER;

void oplusInitRxRfbReturnTask(struct ADAPTER *prAdapter);

#ifdef OPLUS_FEATURE_WIFI_RX_RETURN_TASK_BY_PROJECT

u_int8_t oplusIsRxRfbReturnTaskEnabled(void);

#define IS_RX_RFB_RETURN_TASK_ENABLED(prAdapter) \
		oplusIsRxRfbReturnTaskEnabled()
#else
#define IS_RX_RFB_RETURN_TASK_ENABLED(prAdapter) (TRUE)
#endif /* OPLUS_FEATURE_WIFI_RX_RETURN_TASK_BY_PROJECT */

#endif /* _OPLUS_WIFI_RX_RETURN_TASK_H */