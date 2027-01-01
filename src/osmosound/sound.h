/* What osmo-sound offers on its control socket: the outputs of the computer and the sounds that are played there */

#ifndef _SOUND_H
#define _SOUND_H

/* Before sound_start(): what the command line says. 0 or -EINVAL with a message printed */
int sound_set_output(const char *id);
int sound_add_device(const char *device);
/* setting: "level", "mute" or "rate" of an output; text: <id>=<value> */
int sound_set_out(const char *setting, const char *text);

void sound_start(void);
/* All three with the lock of card.h held, sound_stop() lets go of it while it waits.
 * Returns 1 if something is played, then it has to be called every 5 ms */
int sound_poll(double now);
void sound_stop(void);

#endif /* _SOUND_H */
