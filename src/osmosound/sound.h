/* What osmo-sound offers on its control socket: the sound devices of the computer and what uses them */

#ifndef _SOUND_H
#define _SOUND_H

/* Before sound_start(): what the command line says. 0 or -EINVAL with a message printed */
int sound_add_device(const char *device);
/* records: 1 for the inputs, 0 for the outputs. The one that is used when none is named: */
int sound_set_standard(int records, const char *id);
/* setting: "level", "mute" or "rate"; text: <id>=<value> */
int sound_set_device(int records, const char *setting, const char *text);

void sound_start(void);
/* All three with the lock of card.h held, sound_stop() lets go of it while it waits.
 * Returns 1 if a device is used, then it has to be called every 5 ms */
int sound_poll(double now);
void sound_stop(void);

#endif /* _SOUND_H */
