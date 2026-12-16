/* Mobitex base: gateway between the Palm's CUDP MPAKs and a local server (Palm.Net "Elaine") */

#ifndef _MOBITEX_GATEWAY_H
#define _MOBITEX_GATEWAY_H

#include <stdint.h>

/* The Palm.Net proxy: 10.1.134.165, MAN 100005 (Palm OS SDK INetMgr.h) */
#define MOBITEX_GW_MAN_DEFAULT	0x0186A5
/* raw IP (HPID 5): the gateway MAN of the Palm's identity record */
#define MOBITEX_GW_IP_MAN_DEFAULT	0x018AA0
/* where a Palm VII/VIIx without a MAN of its own sends its activation request */
#define MOBITEX_GW_ACT_MAN_DEFAULT	0x000015
/* the terminal gateway: the BlackBerry mail gateway MAN seen on BellSouth/Cingular (100031),
 * and the MAN a BlackBerry sends its registration to by default (101386) */
#define MOBITEX_GW_TERM_MAN_DEFAULT	0x0186BF
#define MOBITEX_GW_TERM_REG_MAN_DEFAULT	0x018C0A

int mobitex_gw_init(const char *server, const char *bind_addr, uint32_t man, uint32_t ip_man, uint32_t act_man);
void mobitex_gw_exit(void);
uint32_t mobitex_gw_man(void);
uint32_t mobitex_gw_ip_man(void);
uint32_t mobitex_gw_act_man(void);
int mobitex_gw_is_sender(uint32_t man);
int mobitex_gw_uplink_ip(uint32_t sender_man, const uint8_t *pl, int plen);
int mobitex_gw_uplink(uint32_t sender_man, const uint8_t *pl, int plen);
int mobitex_gw_uplink_hpdata(uint32_t sender_man, uint32_t dest_man, const uint8_t *pl, int plen);

int mobitex_gw_tun_init(const char *name, uint32_t ip_man);
void mobitex_gw_tun_exit(void);
int mobitex_gw_tun_is_open(void);
int mobitex_gw_tun_raw(uint32_t sender, const uint8_t *pl, int plen);
int mobitex_gw_tun_cudp(uint32_t sender, uint32_t dest, const uint8_t *pl, int plen);

int mobitex_gw_term_init(const char *server, const uint32_t *mans, int n);
void mobitex_gw_term_exit(void);
int mobitex_gw_is_term_man(uint32_t man);
int mobitex_gw_term_uplink(uint32_t sender_man, uint32_t dest_man, uint8_t ct, const uint8_t *pl, int plen);

void mobitex_gw_drain(void);
void mobitex_gw_returned(const uint8_t *mpak, int len, int ts, int posack);

/* in mobitex.c: queue an HPDATA MPAK to a mobile (base mode); room for one more? */
void mobitex_hpdata_send(uint32_t sender_man, uint32_t dest_man, const uint8_t *payload, int len);
int mobitex_hpdata_room(uint32_t dest_man);
void mobitex_mpak_send(uint32_t sender_man, uint32_t dest_man, uint8_t class_type, const uint8_t *payload, int len);
void mobitex_mpak_return(uint32_t sender_man, uint32_t addressee_man, uint8_t class_type, int ts,
			 const uint8_t *payload, int len);
void mobitex_hpdata_return(uint32_t sender_man, uint32_t addressee_man, int ts, const uint8_t *payload, int len);

#endif
