/* The programs on the backend and their air time, on its control socket */

struct sdr_backend;

/* socket: the name programs give to --sdr-backend; it must stay valid */
void clients_control_start(struct sdr_backend *backend, const char *socket);
/* Follow the programs and frequencies that come and go; from the main loop */
void clients_control_poll(void);
void clients_control_stop(void);
/* Whether a program gets another frequency when it asks for it, also the setting client.tune; from "yes" or "no", 0 or -EINVAL */
int clients_set_tune(const char *text);
int clients_tune(void);
