/* Mobitex base: the gateway between the mobiles, the local servers and the host's IP */

#ifndef _MOBITEX_GATEWAY_H
#define _MOBITEX_GATEWAY_H

#include <stdint.h>

/* The web proxy: address 10.1.134.165, which carries MAN 0x0186A5 (100005) in its low 24 bits */
#define MOBITEX_GW_MAN_DEFAULT	0x0186A5
/* the MAN raw IP datagrams (higher protocol ID 5) go to */
#define MOBITEX_GW_IP_MAN_DEFAULT	0x018AA0
/* where a mobile without a MAN of its own sends its activation request */
#define MOBITEX_GW_ACT_MAN_DEFAULT	0x000015
/* the terminal gateway: the mail gateway MAN (100031), and the MAN a terminal sends its
 * registration to (101386) */
#define MOBITEX_GW_TERM_MAN_DEFAULT	0x0186BF
#define MOBITEX_GW_TERM_REG_MAN_DEFAULT	0x018C0A
/* what the MAN functions return when that gateway is not open: no MAN has this value */
#define MOBITEX_GW_NO_MAN	0xFFFFFFFF

int mobitex_gw_init(const char *server, const char *bind_addr, uint32_t man, uint32_t ip_man, uint32_t act_man);
void mobitex_gw_exit(void);
uint32_t mobitex_gw_man(void);
uint32_t mobitex_gw_ip_man(void);
uint32_t mobitex_gw_act_man(void);
int mobitex_gw_is_sender(uint32_t man);
int mobitex_gw_uplink_ip(uint32_t sender_man, const uint8_t *payload, int len);
int mobitex_gw_uplink(uint32_t sender_man, const uint8_t *payload, int len);
int mobitex_gw_uplink_hpdata(uint32_t sender_man, uint32_t dest_man, const uint8_t *payload, int len);

int mobitex_gw_tun_init(const char *name, uint32_t ip_man);
void mobitex_gw_tun_exit(void);
int mobitex_gw_tun_raw(uint32_t sender, const uint8_t *payload, int len);
int mobitex_gw_tun_cudp(uint32_t sender, uint32_t dest, const uint8_t *payload, int len);

int mobitex_gw_term_init(const char *server, const uint32_t *mans, int n);
void mobitex_gw_term_exit(void);
int mobitex_gw_is_term_man(uint32_t man);
int mobitex_gw_term_uplink(uint32_t sender_man, uint32_t dest_man, uint8_t class_type, const uint8_t *payload,
			   int len);

void mobitex_gw_drain(void);
void mobitex_gw_returned(const uint8_t *mpak, int len, int traffic_state, int posack);

/* in mobitex.c: whether the base has room for one more MPAK to a mobile; whether a matching MPAK to it is queued
 * or being sent; queue an MPAK to it */
int mobitex_hpdata_room(uint32_t dest_man);
int mobitex_mpak_waiting(uint32_t dest_man, int (*same)(const uint8_t *mpak, int len, const void *arg),
			 const void *arg);
void mobitex_mpak_send(uint32_t sender_man, uint32_t dest_man, uint8_t class_type, const uint8_t *payload, int len);
void mobitex_mpak_return(uint32_t sender_man, uint32_t addressee_man, uint8_t class_type, int ts,
			 const uint8_t *payload, int len);
void mobitex_hpdata_return(uint32_t sender_man, uint32_t addressee_man, int ts, const uint8_t *payload, int len);

#endif
