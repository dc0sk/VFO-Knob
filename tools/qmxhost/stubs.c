/* What the QMX client takes from ESP-IDF, on the PC: the log (kept, for
 * fh_logged()), the clock, tasks as threads, a queue; and the QMX's serial port
 * as a TCP socket to the mock (qmx_link.h, where the knob has USB). Adapted from
 * k4host's. See stub/, and flexhost's and uberhost's for the rest. */
#include <errno.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "qmx_link.h"

int uh_verbose = 0;
int uh_tls_inits = 0;

static pthread_mutex_t s_log = PTHREAD_MUTEX_INITIALIZER;
static char  *s_said;
static size_t s_said_n, s_said_cap;

void uh_log(char level, const char *tag, const char *fmt, ...)
{
    char line[600];
    va_list ap;
    va_start(ap, fmt);
    int n = snprintf(line, sizeof line, "%c (%lld) %s: ", level, (long long)(esp_timer_get_time() / 1000), tag);
    vsnprintf(line + n, sizeof line - n, fmt, ap);
    va_end(ap);
    pthread_mutex_lock(&s_log);
    if (uh_verbose || (level != 'D' && level != 'V')) fprintf(stderr, "%s\n", line);
    const size_t l = strlen(line);
    if (s_said_n + l + 2 > s_said_cap) {
        s_said_cap = (s_said_n + l + 2) * 2;
        s_said = realloc(s_said, s_said_cap);
    }
    memcpy(s_said + s_said_n, line, l);
    s_said_n += l;
    s_said[s_said_n++] = '\n';
    s_said[s_said_n] = 0;
    pthread_mutex_unlock(&s_log);
}

bool fh_logged(const char *needle)
{
    pthread_mutex_lock(&s_log);
    const bool yes = s_said && strstr(s_said, needle);
    pthread_mutex_unlock(&s_log);
    return yes;
}

const char *esp_err_to_name(esp_err_t e)
{
    static char s[16];
    snprintf(s, sizeof s, "0x%x", e);
    return e == ESP_OK ? "ESP_OK" : e == ESP_FAIL ? "ESP_FAIL" : s;
}

int64_t esp_timer_get_time(void)
{
    static int64_t t0;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    const int64_t us = (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
    if (!t0) t0 = us - 100 * 1000000LL;
    return us - t0;
}

void vTaskDelay(TickType_t ticks) { usleep((useconds_t)(ticks ? ticks : 1) * 1000); }
void vTaskDelete(TaskHandle_t t) { (void)t; pthread_exit(NULL); }

typedef struct { void (*fn)(void *); void *arg; } tramp_t;
static void *trampoline(void *p)
{
    tramp_t t = *(tramp_t *)p;
    free(p);
    t.fn(t.arg);
    return NULL;
}
BaseType_t xTaskCreatePinnedToCoreWithCaps(void (*fn)(void *), const char *name, uint32_t stack, void *arg,
                                           UBaseType_t prio, TaskHandle_t *out, BaseType_t core, uint32_t caps)
{
    (void)name; (void)stack; (void)prio; (void)core; (void)caps;
    tramp_t *t = malloc(sizeof *t);
    t->fn = fn; t->arg = arg;
    pthread_t th;
    if (pthread_create(&th, NULL, trampoline, t)) return 0;
    pthread_detach(th);
    if (out) *out = (TaskHandle_t)th;
    return pdPASS;
}
BaseType_t xTaskCreatePinnedToCore(void (*fn)(void *), const char *name, uint32_t stack, void *arg,
                                   UBaseType_t prio, TaskHandle_t *out, BaseType_t core)
{
    return xTaskCreatePinnedToCoreWithCaps(fn, name, stack, arg, prio, out, core, 0);
}

/* ---- heap */
size_t heap_caps_get_minimum_free_size(uint32_t caps) { (void)caps; return 100000; }
void heap_caps_monitor_local_minimum_free_size_start(void) {}
size_t heap_caps_get_free_size(uint32_t caps) { (void)caps; return 100000; }
size_t heap_caps_get_largest_free_block(uint32_t caps) { (void)caps; return 50000; }
int heap_caps_register_failed_alloc_callback(esp_alloc_failed_hook_t cb) { (void)cb; return 0; }

/* A restart ends the run (exit 3) -- unless a scenario expects one: the PTT
 * ladder's last rung is a reboot, and the unplug scenarios ask whether it came.
 * A reboot stops everything the knob was doing, so the task that asked for it
 * stops here, and nothing more is said to the radio -- which is what the radio's
 * own CAT timeout is for. */
static volatile int s_restarts;
static bool s_restart_ok;
void qh_restart_ok(bool ok) { s_restart_ok = ok; }
int  fh_restarts(void) { return s_restarts; }
void esp_restart(void)
{
    fprintf(stderr, "esp_restart()\n");
    if (!s_restart_ok) exit(3);
    s_restarts++;
    pthread_exit(NULL);
}
esp_err_t esp_register_shutdown_handler(shutdown_handler_t h) { (void)h; return ESP_OK; }

/* ---- a queue of fixed-size items */
struct fh_queue { pthread_mutex_t m; pthread_cond_t c; size_t item, n, head, count; uint8_t *buf; };
QueueHandle_t xQueueCreate(UBaseType_t n, UBaseType_t item)
{
    struct fh_queue *q = calloc(1, sizeof *q);
    pthread_mutex_init(&q->m, NULL);
    pthread_cond_init(&q->c, NULL);
    q->item = item; q->n = n;
    q->buf = calloc(n, item);
    return q;
}
BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait)
{
    (void)wait;
    pthread_mutex_lock(&q->m);
    if (q->count == q->n) { pthread_mutex_unlock(&q->m); return pdFALSE; }
    memcpy(q->buf + ((q->head + q->count) % q->n) * q->item, item, q->item);
    q->count++;
    pthread_cond_signal(&q->c);
    pthread_mutex_unlock(&q->m);
    return pdTRUE;
}
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t wait)
{
    pthread_mutex_lock(&q->m);
    if (!q->count && wait) {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_nsec += (long)wait * 1000000L;
        ts.tv_sec += ts.tv_nsec / 1000000000L;
        ts.tv_nsec %= 1000000000L;
        pthread_cond_timedwait(&q->c, &q->m, &ts);
    }
    if (!q->count) { pthread_mutex_unlock(&q->m); return pdFALSE; }
    memcpy(item, q->buf + q->head * q->item, q->item);
    q->head = (q->head + 1) % q->n;
    q->count--;
    pthread_mutex_unlock(&q->m);
    return pdTRUE;
}

/* ---- the radio's serial port, as a socket to the mock */
static int s_port, s_fd = -1;
void qh_set_port(int port) { s_port = port; }

void qmx_link_start(void) {}
bool qmx_link_present(void) { return s_port > 0; }

bool qmx_link_open(void)
{
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in to = { .sin_family = AF_INET, .sin_port = htons((uint16_t)s_port) };
    inet_aton("127.0.0.1", &to.sin_addr);
    if (fd < 0 || connect(fd, (struct sockaddr *)&to, sizeof to) != 0) {
        if (fd >= 0) close(fd);
        return false;
    }
    s_fd = fd;
    return true;
}

int qmx_link_read(uint8_t *buf, size_t n, uint32_t ms)
{
    const int fd = s_fd;
    if (fd < 0) return -1;
    fd_set rs;
    FD_ZERO(&rs);
    FD_SET(fd, &rs);
    struct timeval tv = { .tv_sec = 0, .tv_usec = (suseconds_t)ms * 1000 };
    if (select(fd + 1, &rs, NULL, NULL, &tv) <= 0) return 0;
    const ssize_t k = recv(fd, buf, n, 0);
    if (k == 0) return -1;
    if (k < 0) return (errno == EAGAIN || errno == EINTR) ? 0 : -1;
    return (int)k;
}

bool qmx_link_write(const uint8_t *buf, size_t n)
{
    const int fd = s_fd;
    while (fd >= 0 && n > 0) {
        const ssize_t k = send(fd, buf, n, MSG_NOSIGNAL);
        if (k <= 0) return false;
        buf += k;
        n -= (size_t)k;
    }
    return fd >= 0;
}

void qmx_link_close(void)
{
    const int fd = s_fd;
    s_fd = -1;
    if (fd >= 0) close(fd);
}
