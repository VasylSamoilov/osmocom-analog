/* rpitx backend - Raspberry Pi GPIO RF transmitter via librpitx
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef RPITX_H
#define RPITX_H

/* Two carriers on one rpitx: the second one gets this level relative to the
 * first, see rpitx.c. */
#define RPITX_DEFAULT_RATIO	0.6
/* GPIO4 drive level 0..7 (2..16 mA): the strongest unless asked */
#define RPITX_DEFAULT_DRIVE	7

int rpitx_open(double tx_frequency, double rate, double tx_gain, int drive);
int rpitx_start(void);
int rpitx_send(float *buff, int num);
void rpitx_close(void);
int rpitx_get_tosend(int buffer_size);
int rpitx_tx_device_paced(void);
/* 1: key the carrier by the IQ level (default); 0: once on, it stays on, the
 * frequency held where the level is low */
void rpitx_set_keying(int keying);
/* another drive level (0..7), also while it transmits; 0, -EINVAL or -ENODEV */
int rpitx_set_drive(int drive);
/* samples written and not on the air yet (the DMA ring and the PCM FIFO),
 * -1 while the DMA is not running; from the writing thread only */
int rpitx_tx_queued(void);
/* the DMA ring's length (s), 0 when not open */
double rpitx_fifo_seconds(void);
/* our carrier's error as estimated, against the start (ppm): its correction's
 * moves minus the crystal's as measured (between certain fits only); 0, -1
 * not open */
int rpitx_tx_freq_error(double *ppm);
int rpitx_tx_rate_error(double *ppm);

#endif /* RPITX_H */
