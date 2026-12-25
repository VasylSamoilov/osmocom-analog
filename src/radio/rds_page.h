/* RDS paging calls from the FIFO and from the control socket */

#ifndef RDS_PAGE_H
#define RDS_PAGE_H

#include "../libcontrol/control.h"
#include "rds.h"

/* A line of the FIFO, address,type,options,message; it is changed */
void rds_page_line(rds_tx_app_t *app, char *line);

/* The action "page" of the control socket: its arguments, and what it does */
typedef struct rds_page_args {
	char	to[8];
	int	type;
	char	text[4 * RDS_PAGING_MSG_MAX + 1];
	int	charset;
	int	repeat;
	double	interval;
	int	priority;
	int	tonetype, ni, cc, opc;
} rds_page_args_t;

extern const setting_t rds_page_args[];
int rds_page_run(rds_tx_app_t *app, const void *args, json_out_t *result, char *why, size_t len);

#endif /* RDS_PAGE_H */
