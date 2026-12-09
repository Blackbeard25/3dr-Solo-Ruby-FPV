/*
 * artoo_link - wfb-ng ground daemon for the STOCK 3DR Solo controller iMX6.
 *
 * Replaces the SoloLink controller processes (stm32, pair_server, app_server,
 * telem_ctrl) with one static binary that works on the stock 3DR Yocto image:
 *
 *   artoo STM32 (/dev/ttymxc1, SLIP)  <->  artoo_link  <->  wfb_tx / wfb_rx (localhost UDP)
 *                                              |
 *                                              +-- MAVLink to tablets/PCs on the controller WiFi:
 *                                              |     UDP 14550 (QGroundControl), TCP 5760 (Mission Planner)
 *                                              +-- video: RTSP server (rtsp://10.1.1.1:8554/solo),
 *                                              |     UDP push to GCS clients (:5600), and a copy to the
 *                                              |     stock app_streamer -> hdmiout (controller HDMI port)
 *                                              +-- link RSSI (wfb_rx stats on stdin) -> artoo LCD bars + GCS
 *
 * RC is sent as the stock 26 byte SoloLink packet so the drone's stock `pixrc`
 * (RC -> DSM -> Pixhawk, with its 0.4 s failsafe) is reused unchanged.
 *
 * Same behaviour as Controller/artoo-bridge (Python) where they overlap; this
 * one exists because the stock controller has no Python 3.
 *
 * Build:  arm-linux-gnueabihf-gcc -static -O2 artoo_link.c -o artoo_link
 *         gcc -O2 artoo_link.c -o artoo_link        (host, for testing)
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define VERSION "0.1.0"

/* ------------------------------------------------------------------ util */

static int verbose;

static void logmsg(const char *fmt, ...)
{
    va_list ap;
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    fprintf(stderr, "%ld.%03ld artoo_link: ", (long)ts.tv_sec, ts.tv_nsec / 1000000);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
}
#define DBG(...) do { if (verbose) logmsg(__VA_ARGS__); } while (0)

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

static uint64_t realtime_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000;
}

static int parse_hostport(const char *s, struct sockaddr_in *out)
{
    char host[64];
    const char *c = strrchr(s, ':');
    if (!c || (size_t)(c - s) >= sizeof host)
        return -1;
    memcpy(host, s, c - s);
    host[c - s] = 0;
    memset(out, 0, sizeof *out);
    out->sin_family = AF_INET;
    out->sin_port = htons(atoi(c + 1));
    return inet_pton(AF_INET, host, &out->sin_addr) == 1 ? 0 : -1;
}

static int udp_socket(const char *bind_ip, int port, int bcast)
{
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    int one = 1;
    struct sockaddr_in a;
    if (fd < 0)
        return -1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    if (bcast)
        setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &one, sizeof one);
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    inet_pton(AF_INET, bind_ip, &a.sin_addr);
    if (bind(fd, (struct sockaddr *)&a, sizeof a) < 0) {
        logmsg("bind %s:%d: %s", bind_ip, port, strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

static int tcp_listener(int port)
{
    int fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
    int one = 1;
    struct sockaddr_in a;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(fd, (struct sockaddr *)&a, sizeof a) < 0 || listen(fd, 4) < 0) {
        logmsg("tcp listen %d: %s", port, strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

static void run_cmd(const char *cmd)
{
    pid_t p = fork();
    if (p == 0) {
        setsid();
        execl("/bin/sh", "sh", "-c", cmd, (char *)NULL);
        _exit(127);
    }
}

/* ------------------------------------------------------------------ SLIP / host protocol */

enum {
    SLIP_END = 0xC0, SLIP_ESC = 0xDB, SLIP_ESC_END = 0xDC, SLIP_ESC_ESC = 0xDD,
};

enum MsgID {
    M_NOP = 0, M_DSM_CHANNELS = 1, M_SYS_INFO = 3, M_MAVLINK = 4, M_PAIR_CONFIRM = 8,
    M_SHUTDOWN_REQUEST = 10, M_BUTTON_EVENT = 13, M_INPUT_REPORT = 14,
    M_SET_SHOT_INFO = 17, M_LOCKOUT_STATE = 19, M_SET_TELEM_UNITS = 24,
    M_INVALID_STICK_INPUTS = 25, M_SOLO_APP_CONNECTION = 26,
};

struct slipdec {
    uint8_t buf[600];
    int len, synced, esc;
};

static int stm32_fd = -1;
static uint64_t stm32_tx_bytes, stm32_rx_bytes;

static void stm32_send(uint8_t id, const void *payload, int len)
{
    uint8_t out[2 * 600 + 4];
    int n = 0, i;
    const uint8_t *p = payload;
    if (stm32_fd < 0 || len > 590)
        return;
    out[n++] = SLIP_END;
    for (i = -1; i < len; i++) {
        uint8_t b = i < 0 ? id : p[i];
        if (b == SLIP_END) { out[n++] = SLIP_ESC; out[n++] = SLIP_ESC_END; }
        else if (b == SLIP_ESC) { out[n++] = SLIP_ESC; out[n++] = SLIP_ESC_ESC; }
        else out[n++] = b;
    }
    out[n++] = SLIP_END;
    /* 115200 baud is ~11.5 kB/s and the stm32 rx ring is 2 kB: never block */
    if (write(stm32_fd, out, n) == n)
        stm32_tx_bytes += n;
}

/* ------------------------------------------------------------------ MAVLink */

struct msginfo { uint32_t id; uint8_t crc_extra, v1len; };

/* crc extras and v1 lengths verified against pymavlink (see artoo-bridge tests) */
static const struct msginfo MSGS[] = {
    {0, 50, 9}, {1, 124, 31}, {11, 89, 6}, {24, 24, 30}, {33, 104, 28}, {39, 254, 37},
    {40, 230, 4}, {66, 148, 6}, {70, 124, 18}, {74, 20, 20}, {76, 152, 33}, {77, 143, 3},
    {109, 185, 9}, {158, 134, 14}, {193, 71, 22}, {252, 44, 18}, {253, 83, 51},
};
/* what the artoo display firmware consumes */
static const uint32_t ARTOO_WANTS[] = {0, 1, 11, 24, 33, 39, 74, 77, 109, 158, 193, 252, 253};

static const struct msginfo *msg_lookup(uint32_t id)
{
    unsigned i;
    for (i = 0; i < sizeof MSGS / sizeof MSGS[0]; i++)
        if (MSGS[i].id == id)
            return &MSGS[i];
    return NULL;
}

static int artoo_wants(uint32_t id)
{
    unsigned i;
    for (i = 0; i < sizeof ARTOO_WANTS / sizeof ARTOO_WANTS[0]; i++)
        if (ARTOO_WANTS[i] == id)
            return 1;
    return 0;
}

static uint16_t x25(const uint8_t *d, int n, uint16_t crc)
{
    while (n--) {
        uint8_t tmp = *d++ ^ (uint8_t)crc;
        tmp ^= tmp << 4;
        crc = (crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ (tmp >> 4);
    }
    return crc;
}

struct mavframe {
    const uint8_t *raw;
    int rawlen, version;
    uint8_t seq, sysid, compid;
    uint32_t msgid;
    const uint8_t *payload;
    int plen;
};

struct mavparser {
    uint8_t buf[2048];
    int len;
};

typedef void (*frame_cb)(const struct mavframe *f, void *ctx);

static void mav_feed(struct mavparser *p, const uint8_t *data, int n, frame_cb cb, void *ctx)
{
    while (n > 0) {
        int take = (int)sizeof p->buf - p->len;
        if (take > n)
            take = n;
        memcpy(p->buf + p->len, data, take);
        p->len += take;
        data += take;
        n -= take;

        for (;;) {
            int i = 0, total, plen;
            struct mavframe f;
            const struct msginfo *mi;
            while (i < p->len && p->buf[i] != 0xFE && p->buf[i] != 0xFD)
                i++;
            if (i) {
                memmove(p->buf, p->buf + i, p->len - i);
                p->len -= i;
            }
            if (p->len < 3)
                break;
            plen = p->buf[1];
            if (p->buf[0] == 0xFE)
                total = 8 + plen;
            else
                total = 12 + plen + ((p->buf[2] & 1) ? 13 : 0);
            if (p->len < total)
                break;
            memset(&f, 0, sizeof f);
            f.raw = p->buf;
            f.rawlen = total;
            f.plen = plen;
            if (p->buf[0] == 0xFE) {
                f.version = 1;
                f.seq = p->buf[2]; f.sysid = p->buf[3]; f.compid = p->buf[4]; f.msgid = p->buf[5];
                f.payload = p->buf + 6;
            } else {
                f.version = 2;
                f.seq = p->buf[4]; f.sysid = p->buf[5]; f.compid = p->buf[6];
                f.msgid = p->buf[7] | (p->buf[8] << 8) | ((uint32_t)p->buf[9] << 16);
                f.payload = p->buf + 10;
            }
            mi = msg_lookup(f.msgid);
            if (mi) {
                int hdr = f.version == 1 ? 6 : 10;
                uint8_t ce = mi->crc_extra;
                uint16_t crc = x25(&ce, 1, x25(p->buf + 1, hdr - 1 + plen, 0xFFFF));
                uint16_t rx = p->buf[hdr + plen] | (p->buf[hdr + plen + 1] << 8);
                if (crc != rx) {          /* false start: skip a byte, resync */
                    memmove(p->buf, p->buf + 1, p->len - 1);
                    p->len -= 1;
                    continue;
                }
            }
            cb(&f, ctx);
            memmove(p->buf, p->buf + total, p->len - total);
            p->len -= total;
        }
    }
}

/* encode as MAVLink v1, optionally rewriting sysid/compid. returns length or 0 */
static int mav_to_v1(const struct mavframe *f, int sysid, int compid, uint8_t *out)
{
    const struct msginfo *mi = msg_lookup(f->msgid);
    uint8_t ce;
    uint16_t crc;
    int n;
    if (!mi || f->msgid > 255)
        return 0;
    n = mi->v1len;
    out[0] = 0xFE; out[1] = n; out[2] = f->seq;
    out[3] = sysid < 0 ? f->sysid : sysid;
    out[4] = compid < 0 ? f->compid : compid;
    out[5] = f->msgid;
    memset(out + 6, 0, n);
    memcpy(out + 6, f->payload, f->plen < n ? f->plen : n);
    ce = mi->crc_extra;
    crc = x25(&ce, 1, x25(out + 1, 5 + n, 0xFFFF));
    out[6 + n] = crc & 0xFF;
    out[7 + n] = crc >> 8;
    return 8 + n;
}

/* one MAVLink sequence counter per sysid we send as (255 GCS, 10 and 3 radio):
 * a shared counter made ground stations count the gaps as lost packets */
static uint8_t tx_seq[256];

static int mav_pack_v1(uint8_t sysid, uint8_t compid, uint8_t msgid, const uint8_t *payload, int n, uint8_t *out)
{
    const struct msginfo *mi = msg_lookup(msgid);
    uint8_t ce = mi ? mi->crc_extra : 0;
    uint16_t crc;
    out[0] = 0xFE; out[1] = n; out[2] = tx_seq[sysid]++; out[3] = sysid; out[4] = compid; out[5] = msgid;
    memcpy(out + 6, payload, n);
    crc = x25(&ce, 1, x25(out + 1, 5 + n, 0xFFFF));
    out[6 + n] = crc & 0xFF;
    out[7 + n] = crc >> 8;
    return 8 + n;
}

static void put16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

/* ------------------------------------------------------------------ state */

#define MAX_PEERS 8
#define MAX_TCP 4
#define MAX_RTSP 4
#define MAX_FWD 4
#define MAX_BUTTONS 16

struct peer { struct sockaddr_in addr; double seen; };

struct rtsp_client {
    int fd;
    char in[2048];
    int inlen;
    struct sockaddr_in rtp;      /* UDP destination */
    int interleaved;             /* RTP over the TCP connection */
    int playing;
    unsigned session;
};

struct button_action { int button, event; char action[96]; };

static struct {
    /* config */
    const char *stm32_dev;
    int stm32_baud;
    struct sockaddr_in rc_dst;
    int have_rc;
    int mav_in_port;
    struct sockaddr_in mav_out;
    int gcs_port;
    struct sockaddr_in gcs_bcast[MAX_FWD];
    int n_bcast;
    int tcp_port;
    int video_in_port;
    struct sockaddr_in video_fwd[MAX_FWD];
    int n_vfwd;
    int video_gcs_port;
    int rtsp_port;
    const char *shot;
    const char *shutdown_cmd;
    int units;
    int sysid, target_sysid, target_compid;
    int stats_stdin;
    struct button_action buttons[MAX_BUTTONS];
    int n_buttons;

    /* runtime */
    int mav_fd, gcs_fd, tcp_fd, video_fd, vout_fd, rtsp_fd;
    struct peer peers[MAX_PEERS];
    int tcp_clients[MAX_TCP];
    struct mavparser tcp_parsers[MAX_TCP];
    struct rtsp_client rtsp[MAX_RTSP];
    struct slipdec slip;
    struct mavparser veh_parser, gcs_parser, stm32_parser;
    double last_stm32_rx, last_rc, last_gcs_rx, last_handshake;
    int app_conn;
    int handshaken;
    int rc_lost;
    uint16_t rc_seq;
    uint64_t rc_frames, video_pkts;
    /* link stats from wfb_rx */
    int rssi, rssi_valid;
    uint32_t lost, fec;
    int win_rssi;                /* best RX_ANT avg since the last RADIO_STATUS */
    double last_rx_ant;
    double last_vehicle, last_streams_req;
    int stream_hz;
} S;

/* ------------------------------------------------------------------ outputs */

static void to_vehicle(const uint8_t *d, int n)
{
    sendto(S.mav_fd, d, n, 0, (struct sockaddr *)&S.mav_out, sizeof S.mav_out);
}

static int n_live_peers(void)
{
    int i, n = 0;
    double t = now_s();
    for (i = 0; i < MAX_PEERS; i++)
        if (S.peers[i].seen && t - S.peers[i].seen < 10)
            n++;
    return n;
}

static void to_gcs(const uint8_t *d, int n)
{
    int i;
    double t = now_s();
    if (S.gcs_fd >= 0) {
        int live = 0;
        for (i = 0; i < MAX_PEERS; i++) {
            if (!S.peers[i].seen)
                continue;
            if (t - S.peers[i].seen > 10) {
                logmsg("gcs peer %s:%d timed out", inet_ntoa(S.peers[i].addr.sin_addr),
                       ntohs(S.peers[i].addr.sin_port));
                S.peers[i].seen = 0;
                continue;
            }
            sendto(S.gcs_fd, d, n, 0, (struct sockaddr *)&S.peers[i].addr, sizeof S.peers[i].addr);
            live++;
        }
        /* nobody has answered yet: broadcast so QGC (listening on 14550) finds us */
        if (!live)
            for (i = 0; i < S.n_bcast; i++)
                sendto(S.gcs_fd, d, n, 0, (struct sockaddr *)&S.gcs_bcast[i], sizeof S.gcs_bcast[i]);
    }
    for (i = 0; i < MAX_TCP; i++)
        if (S.tcp_clients[i] >= 0)
            if (send(S.tcp_clients[i], d, n, MSG_DONTWAIT | MSG_NOSIGNAL) < 0 && errno != EAGAIN) {
                close(S.tcp_clients[i]);
                S.tcp_clients[i] = -1;
            }
}

static void send_rc(const uint16_t ch[8])
{
    uint8_t pkt[26];
    uint64_t ts = realtime_us();
    int i;
    for (i = 0; i < 8; i++)
        pkt[i] = ts >> (8 * i);
    put16(pkt + 8, S.rc_seq++);
    for (i = 0; i < 8; i++)
        put16(pkt + 10 + 2 * i, ch[i]);
    sendto(S.mav_fd, pkt, sizeof pkt, 0, (struct sockaddr *)&S.rc_dst, sizeof S.rc_dst);
}

static void send_radio_status(void)
{
    uint8_t p[9], out[32];
    int n;
    int8_t r = (int8_t)S.rssi;
    put16(p, S.lost & 0xFFFF);
    put16(p + 2, S.fec & 0xFFFF);
    p[4] = (uint8_t)r; p[5] = (uint8_t)r; p[6] = 100; p[7] = 0; p[8] = 0;
    /* SoloLink convention: sysid 10 compid 0, remrssi = int8 dBm */
    n = mav_pack_v1(10, 0, 109, p, 9, out);
    stm32_send(M_MAVLINK, out, n);
    /* same thing for the GCS, as the radio (sysid 3 / MAV_COMP_ID_TELEMETRY_RADIO like wfb-ng) */
    n = mav_pack_v1(3, 68, 109, p, 9, out);
    to_gcs(out, n);
}

static void send_heartbeat(void)
{
    uint8_t p[9] = {0}, out[32];
    p[4] = 6;    /* MAV_TYPE_GCS */
    p[5] = 8;    /* MAV_AUTOPILOT_INVALID */
    p[7] = 4;    /* MAV_STATE_ACTIVE */
    p[8] = 3;
    to_vehicle(out, mav_pack_v1(S.sysid, 190, 0, p, 9, out));
}

static void send_set_mode(uint32_t mode)
{
    uint8_t p[6], out[32];
    put32(p, mode);
    p[4] = S.target_sysid;
    p[5] = 1;    /* MAV_MODE_FLAG_CUSTOM_MODE_ENABLED */
    to_vehicle(out, mav_pack_v1(S.sysid, 190, 11, p, 6, out));
}

/* ------------------------------------------------------------------ STM32 */

static void stm32_handshake(void)
{
    uint8_t b;
    logmsg("stm32: host handshake");
    stm32_send(M_SYS_INFO, NULL, 0);
    b = S.units;
    stm32_send(M_SET_TELEM_UNITS, &b, 1);
    b = 0;
    stm32_send(M_LOCKOUT_STATE, &b, 1);
    if (S.shot && *S.shot)
        stm32_send(M_SET_SHOT_INFO, S.shot, strlen(S.shot) + 1);
    S.app_conn = -1;
    S.handshaken = 1;
    S.last_handshake = now_s();
}

static void on_stm32_mav_frame(const struct mavframe *f, void *ctx)
{
    (void)ctx;
    to_vehicle(f->raw, f->rawlen);
}

static const char *BUTTON_NAMES[] = {"power", "fly", "rtl", "pause", "a", "b", "preset1", "preset2", "camera"};
static const char *EVENT_NAMES[] = {"press", "release", "click_release", "short_hold", "hold", "long_hold",
                                    "double_click", "hold_release", "long_hold_release"};

static void on_button(int button, int event)
{
    int i;
    if (button < 9 && event < 9)
        DBG("button %s.%s", BUTTON_NAMES[button], EVENT_NAMES[event]);
    for (i = 0; i < S.n_buttons; i++) {
        struct button_action *a = &S.buttons[i];
        if (a->button != button || a->event != event)
            continue;
        logmsg("button %s.%s -> %s", BUTTON_NAMES[button], EVENT_NAMES[event], a->action);
        if (!strncmp(a->action, "mode:", 5))
            send_set_mode(atoi(a->action + 5));
        else if (!strncmp(a->action, "exec:", 5))
            run_cmd(a->action + 5);
    }
}

static void on_stm32_packet(const uint8_t *p, int n)
{
    uint8_t id = p[0];
    p++; n--;
    switch (id) {
    case M_DSM_CHANNELS:
        if (n >= 16) {
            uint16_t ch[8];
            int i;
            for (i = 0; i < 8; i++)
                ch[i] = p[2 * i] | (p[2 * i + 1] << 8);
            if (S.have_rc)
                send_rc(ch);
            S.rc_frames++;
            S.last_rc = now_s();
            if (S.rc_lost) {
                logmsg("rc: receiving stick data");
                S.rc_lost = 0;
            }
        }
        break;
    case M_MAVLINK:
        mav_feed(&S.stm32_parser, p, n, on_stm32_mav_frame, NULL);
        break;
    case M_BUTTON_EVENT:
        if (n >= 4)
            on_button(p[0], p[1]);
        break;
    case M_SYS_INFO:
        if (n >= 14) {
            char ver[64];
            int vl = n - 14 < 63 ? n - 14 : 63;
            memcpy(ver, p + 14, vl);
            ver[vl] = 0;
            logmsg("stm32: hw %d fw %s", p[12] | (p[13] << 8), ver);
        }
        break;
    case M_SHUTDOWN_REQUEST:
        logmsg("stm32: power button shutdown request");
        if (S.shutdown_cmd && *S.shutdown_cmd)
            run_cmd(S.shutdown_cmd);
        break;
    case M_INVALID_STICK_INPUTS:
        logmsg("stm32: invalid stick input reported");
        break;
    default:
        break;
    }
}

static void stm32_read(void)
{
    uint8_t buf[512];
    int n = read(stm32_fd, buf, sizeof buf), i;
    if (n <= 0)
        return;
    stm32_rx_bytes += n;
    S.last_stm32_rx = now_s();
    for (i = 0; i < n; i++) {
        uint8_t b = buf[i];
        struct slipdec *d = &S.slip;
        if (!d->synced) {
            if (b == SLIP_END) { d->synced = 1; d->len = 0; d->esc = 0; }
            continue;
        }
        if (d->esc) {
            d->esc = 0;
            if (b == SLIP_ESC_END) b = SLIP_END;
            else if (b == SLIP_ESC_ESC) b = SLIP_ESC;
            if (d->len < (int)sizeof d->buf) d->buf[d->len++] = b;
            continue;
        }
        if (b == SLIP_END) {
            if (d->len)
                on_stm32_packet(d->buf, d->len);
            d->len = 0;
        } else if (b == SLIP_ESC) {
            d->esc = 1;
        } else if (d->len < (int)sizeof d->buf) {
            d->buf[d->len++] = b;
        }
    }
}

static int open_serial(const char *dev, int baud)
{
    struct termios t;
    speed_t sp = baud == 57600 ? B57600 : baud == 230400 ? B230400 : B115200;
    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        logmsg("open %s: %s", dev, strerror(errno));
        return -1;
    }
    memset(&t, 0, sizeof t);
    if (tcgetattr(fd, &t) == 0) {
        cfmakeraw(&t);
        t.c_cflag |= CLOCAL | CREAD;
        t.c_cflag &= ~(CRTSCTS | CSTOPB | PARENB);
        t.c_cc[VMIN] = 0;
        t.c_cc[VTIME] = 0;
        cfsetispeed(&t, sp);
        cfsetospeed(&t, sp);
        tcsetattr(fd, TCSANOW, &t);
        tcflush(fd, TCIOFLUSH);
    }
    return fd;
}

/* ------------------------------------------------------------------ vehicle / GCS MAVLink */

static void on_vehicle_frame(const struct mavframe *f, void *ctx)
{
    uint8_t out[300];
    int n = 0;
    int from_ap = f->sysid == S.target_sysid && f->compid == S.target_compid;
    (void)ctx;
    if (from_ap && f->msgid == 0)
        S.last_vehicle = now_s();
    if (!artoo_wants(f->msgid))
        return;
    if (from_ap)
        n = mav_to_v1(f, 1, 1, out);      /* artoo only listens to sysid 1 / compid 1 */
    else if (f->sysid == S.target_sysid && f->compid == 154)
        n = mav_to_v1(f, 1, -1, out);     /* Solo gimbal */
    if (n)
        stm32_send(M_MAVLINK, out, n);
}

static void on_gcs_frame(const struct mavframe *f, void *ctx)
{
    (void)ctx;
    to_vehicle(f->raw, f->rawlen);
}

static void vehicle_read(void)
{
    uint8_t buf[4096];
    int n;
    while ((n = recv(S.mav_fd, buf, sizeof buf, 0)) > 0) {
        to_gcs(buf, n);                   /* raw pass-through: single source */
        mav_feed(&S.veh_parser, buf, n, on_vehicle_frame, NULL);
    }
}

/* Our own broadcasts (GCS discovery on 10.1.1.255) are looped back to our own
 * socket by the kernel. Without this check artoo_link registered itself as a GCS:
 * telemetry was echoed back up to the vehicle, the stream requests were skipped
 * ("GCS connected") and the artoo showed the app icon. */
static int is_own_addr(struct in_addr a)
{
    static in_addr_t cache[16];
    static int n;
    static double stamp;
    double t = now_s();
    int i;
    if (a.s_addr == htonl(INADDR_LOOPBACK))
        return 0;                     /* local tools (tests, QGC on the same box) are fine */
    if (t - stamp > 10.0) {           /* interfaces/addresses can change (hostapd restart) */
        struct ifaddrs *ifa, *it;
        n = 0;
        stamp = t;
        if (getifaddrs(&ifa) == 0) {
            for (it = ifa; it && n < 16; it = it->ifa_next)
                if (it->ifa_addr && it->ifa_addr->sa_family == AF_INET)
                    cache[n++] = ((struct sockaddr_in *)it->ifa_addr)->sin_addr.s_addr;
            freeifaddrs(ifa);
        }
    }
    for (i = 0; i < n; i++)
        if (cache[i] == a.s_addr)
            return 1;
    return 0;
}

static void gcs_udp_read(void)
{
    uint8_t buf[4096];
    struct sockaddr_in from;
    socklen_t fl = sizeof from;
    int n, i, slot;
    while ((n = recvfrom(S.gcs_fd, buf, sizeof buf, 0, (struct sockaddr *)&from, &fl)) > 0) {
        double t = now_s();
        if (from.sin_port == htons(S.gcs_port) && is_own_addr(from.sin_addr)) {
            fl = sizeof from;
            continue;                 /* our own looped-back broadcast */
        }
        S.last_gcs_rx = t;
        slot = -1;
        for (i = 0; i < MAX_PEERS; i++)
            if (S.peers[i].seen && S.peers[i].addr.sin_addr.s_addr == from.sin_addr.s_addr &&
                S.peers[i].addr.sin_port == from.sin_port) {
                slot = i;
                break;
            }
        if (slot < 0) {
            for (i = 0; i < MAX_PEERS && slot < 0; i++)
                if (!S.peers[i].seen)
                    slot = i;
            if (slot >= 0)
                logmsg("gcs peer %s:%d connected", inet_ntoa(from.sin_addr), ntohs(from.sin_port));
        }
        if (slot >= 0) {
            S.peers[slot].addr = from;
            S.peers[slot].seen = t;
        }
        mav_feed(&S.gcs_parser, buf, n, on_gcs_frame, NULL);
        fl = sizeof from;
    }
}

/* ------------------------------------------------------------------ video + RTSP */

static int rtsp_has_ip(in_addr_t ip)
{
    int i;
    for (i = 0; i < MAX_RTSP; i++)
        if (S.rtsp[i].fd >= 0 && S.rtsp[i].playing && S.rtsp[i].rtp.sin_addr.s_addr == ip)
            return 1;
    return 0;
}

static void video_read(void)
{
    uint8_t buf[2048];
    int n, i, j;
    while ((n = recv(S.video_fd, buf, sizeof buf, 0)) > 0) {
        S.video_pkts++;
        for (i = 0; i < S.n_vfwd; i++)
            sendto(S.vout_fd, buf, n, 0, (struct sockaddr *)&S.video_fwd[i], sizeof S.video_fwd[i]);
        if (S.video_gcs_port) {
            double t = now_s();
            for (i = 0; i < MAX_PEERS; i++) {
                struct sockaddr_in d;
                int dup = 0;
                if (!S.peers[i].seen || t - S.peers[i].seen > 10)
                    continue;
                if (rtsp_has_ip(S.peers[i].addr.sin_addr.s_addr))
                    continue;             /* already watching over RTSP */
                for (j = 0; j < i; j++)
                    if (S.peers[j].seen && S.peers[j].addr.sin_addr.s_addr == S.peers[i].addr.sin_addr.s_addr)
                        dup = 1;
                if (dup)
                    continue;
                d = S.peers[i].addr;
                d.sin_port = htons(S.video_gcs_port);
                sendto(S.vout_fd, buf, n, 0, (struct sockaddr *)&d, sizeof d);
            }
        }
        for (i = 0; i < MAX_RTSP; i++) {
            struct rtsp_client *c = &S.rtsp[i];
            if (c->fd < 0 || !c->playing)
                continue;
            if (c->interleaved) {
                uint8_t hdr[4] = {'$', 0, (uint8_t)(n >> 8), (uint8_t)n};
                struct iovec iov[2];
                struct msghdr mh;
                memset(&mh, 0, sizeof mh);
                iov[0].iov_base = hdr; iov[0].iov_len = 4;
                iov[1].iov_base = buf; iov[1].iov_len = n;
                mh.msg_iov = iov; mh.msg_iovlen = 2;
                sendmsg(c->fd, &mh, MSG_DONTWAIT | MSG_NOSIGNAL);   /* drop if the socket is full */
            } else {
                sendto(S.vout_fd, buf, n, 0, (struct sockaddr *)&c->rtp, sizeof c->rtp);
            }
        }
    }
}

static void rtsp_close(struct rtsp_client *c)
{
    if (c->fd >= 0) {
        logmsg("rtsp: client closed");
        close(c->fd);
    }
    c->fd = -1;
    c->playing = 0;
}

static int hdr_value(const char *req, const char *name, char *out, int outlen)
{
    const char *p = req;
    int nl = strlen(name);
    while ((p = strchr(p, '\n')) != NULL) {
        p++;
        if (!strncasecmp(p, name, nl) && p[nl] == ':') {
            const char *v = p + nl + 1, *e;
            int l;
            while (*v == ' ')
                v++;
            e = strpbrk(v, "\r\n");
            l = e ? e - v : (int)strlen(v);
            if (l >= outlen)
                l = outlen - 1;
            memcpy(out, v, l);
            out[l] = 0;
            return 1;
        }
    }
    return 0;
}

static void rtsp_reply(struct rtsp_client *c, const char *cseq, const char *extra, const char *body)
{
    char out[2048];
    int n = snprintf(out, sizeof out, "RTSP/1.0 200 OK\r\nCSeq: %s\r\nServer: artoo_link/" VERSION "\r\n%s",
                     cseq, extra ? extra : "");
    if (body)
        n += snprintf(out + n, sizeof out - n, "Content-Length: %d\r\n\r\n%s", (int)strlen(body), body);
    else
        n += snprintf(out + n, sizeof out - n, "\r\n");
    send(c->fd, out, n, MSG_NOSIGNAL);
}

static void rtsp_handle(struct rtsp_client *c, char *req)
{
    char method[16] = "", url[256] = "", cseq[16] = "0", transport[256], extra[512];
    struct sockaddr_in me;
    socklen_t ml = sizeof me;
    sscanf(req, "%15s %255s", method, url);
    hdr_value(req, "CSeq", cseq, sizeof cseq);
    getsockname(c->fd, (struct sockaddr *)&me, &ml);
    DBG("rtsp: %s %s", method, url);

    if (!strcmp(method, "OPTIONS")) {
        rtsp_reply(c, cseq, "Public: OPTIONS, DESCRIBE, SETUP, PLAY, TEARDOWN, GET_PARAMETER\r\n", NULL);
    } else if (!strcmp(method, "DESCRIBE")) {
        char sdp[512];
        snprintf(sdp, sizeof sdp,
                 "v=0\r\no=- 0 0 IN IP4 %s\r\ns=3DR Solo\r\nc=IN IP4 0.0.0.0\r\nt=0 0\r\n"
                 "m=video 0 RTP/AVP 96\r\na=rtpmap:96 H264/90000\r\na=fmtp:96 packetization-mode=1\r\n"
                 "a=control:track0\r\n", inet_ntoa(me.sin_addr));
        snprintf(extra, sizeof extra, "Content-Base: %s/\r\nContent-Type: application/sdp\r\n", url);
        rtsp_reply(c, cseq, extra, sdp);
    } else if (!strcmp(method, "SETUP")) {
        struct sockaddr_in vo;
        socklen_t vl = sizeof vo;
        if (!c->session)
            c->session = (unsigned)rand() | 1u;
        transport[0] = 0;
        hdr_value(req, "Transport", transport, sizeof transport);
        if (strstr(transport, "RTP/AVP/TCP")) {
            c->interleaved = 1;
            snprintf(extra, sizeof extra, "Transport: RTP/AVP/TCP;unicast;interleaved=0-1\r\nSession: %08X\r\n",
                     c->session);
        } else {
            char *cp = strstr(transport, "client_port=");
            int p0 = cp ? atoi(cp + 12) : 5600;
            struct sockaddr_in peer;
            socklen_t pl = sizeof peer;
            getpeername(c->fd, (struct sockaddr *)&peer, &pl);
            c->interleaved = 0;
            c->rtp = peer;
            c->rtp.sin_port = htons(p0);
            getsockname(S.vout_fd, (struct sockaddr *)&vo, &vl);
            snprintf(extra, sizeof extra,
                     "Transport: RTP/AVP;unicast;client_port=%d-%d;server_port=%d-%d\r\nSession: %08X\r\n",
                     p0, p0 + 1, ntohs(vo.sin_port), ntohs(vo.sin_port) + 1, c->session);
        }
        rtsp_reply(c, cseq, extra, NULL);
    } else if (!strcmp(method, "PLAY")) {
        snprintf(extra, sizeof extra, "Session: %08X\r\nRange: npt=0.000-\r\n", c->session);
        rtsp_reply(c, cseq, extra, NULL);
        c->playing = 1;
        logmsg("rtsp: %s playing (%s)", inet_ntoa(c->rtp.sin_addr), c->interleaved ? "tcp" : "udp");
    } else if (!strcmp(method, "TEARDOWN")) {
        snprintf(extra, sizeof extra, "Session: %08X\r\n", c->session);
        rtsp_reply(c, cseq, extra, NULL);
        c->playing = 0;
    } else if (!strcmp(method, "GET_PARAMETER") || !strcmp(method, "SET_PARAMETER")) {
        snprintf(extra, sizeof extra, "Session: %08X\r\n", c->session);
        rtsp_reply(c, cseq, extra, NULL);
    } else {
        char out[128];
        int n = snprintf(out, sizeof out, "RTSP/1.0 501 Not Implemented\r\nCSeq: %s\r\n\r\n", cseq);
        send(c->fd, out, n, MSG_NOSIGNAL);
    }
}

static void rtsp_read(struct rtsp_client *c)
{
    int n = recv(c->fd, c->in + c->inlen, sizeof c->in - 1 - c->inlen, 0);
    char *end;
    if (n <= 0) {
        if (n == 0 || (errno != EAGAIN && errno != EINTR))
            rtsp_close(c);
        return;
    }
    c->inlen += n;
    c->in[c->inlen] = 0;
    for (;;) {
        int used;
        /* interleaved RTCP from the client: '$' ch len16 data */
        if (c->inlen >= 4 && c->in[0] == '$') {
            int l = 4 + (((uint8_t)c->in[2] << 8) | (uint8_t)c->in[3]);
            if (c->inlen < l)
                break;
            memmove(c->in, c->in + l, c->inlen - l);
            c->inlen -= l;
            c->in[c->inlen] = 0;
            continue;
        }
        end = strstr(c->in, "\r\n\r\n");
        if (!end)
            break;
        end[2] = 0;
        rtsp_handle(c, c->in);
        if (c->fd < 0)
            return;
        used = end + 4 - c->in;
        memmove(c->in, c->in + used, c->inlen - used);
        c->inlen -= used;
        c->in[c->inlen] = 0;
    }
    if (c->inlen >= (int)sizeof c->in - 1)
        c->inlen = 0;
}

/* ------------------------------------------------------------------ wfb_rx stats on stdin */

static char stats_line[512];
static int stats_len;

/* Several wfb_rx instances (video and MAVLink streams) can write their -l stats to
 * our stdin. Lines are aggregated and turned into one RADIO_STATUS per second from
 * the main loop, so a stream that is idle (no camera = no video) cannot blank the
 * signal bars while another stream is receiving. */
static void stats_parse(char *line)
{
    char *f[8];
    int nf = 0;
    char *save, *tok = strtok_r(line, "\t", &save);
    while (tok && nf < 8) {
        f[nf++] = tok;
        tok = strtok_r(NULL, "\t", &save);
    }
    if (nf >= 5 && !strcmp(f[1], "RX_ANT")) {
        /* ts RX_ANT freq:mcs:bw ant count:rssi_min:rssi_avg:rssi_max:snr... */
        int count, rmin, ravg;
        if (sscanf(f[4], "%d:%d:%d", &count, &rmin, &ravg) == 3 && count > 0) {
            if (ravg > S.win_rssi)
                S.win_rssi = ravg;
            S.last_rx_ant = now_s();
        }
    } else if (nf >= 3 && !strcmp(f[1], "PKT")) {
        unsigned v[13] = {0};
        sscanf(f[2], "%u:%u:%u:%u:%u:%u:%u:%u:%u", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7], &v[8]);
        S.fec += v[6];
        S.lost += v[7];
        S.rssi_valid = 1;
    }
}

static void link_stats_tick(double t)
{
    if (!S.rssi_valid)
        return;                       /* no wfb_rx stats on stdin */
    S.rssi = t - S.last_rx_ant < 1.5 ? S.win_rssi : -128;
    if (S.rssi > 0)
        S.rssi = 0;                   /* very close range can read above 0 dBm */
    S.win_rssi = -128;
    send_radio_status();
}

/* Ask the autopilot for the telemetry the artoo screen shows. On the stock Solo
 * the SoloLink services requested these; ArduPilot otherwise only sends HEARTBEAT
 * (SRx_* = 0), so the screen shows "connected" with no GPS/battery. Only done while
 * no ground station is connected - a GCS makes its own requests. */
static void request_streams(void)
{
    /* MAV_DATA_STREAM: 2 EXTENDED_STATUS (SYS_STATUS, GPS_RAW_INT), 6 POSITION,
     * 10 EXTRA1 (ATTITUDE), 11 EXTRA2 (VFR_HUD), 12 EXTRA3 (EKF, battery) */
    static const uint8_t ids[] = {2, 6, 10, 11, 12};
    unsigned i;
    for (i = 0; i < sizeof ids; i++) {
        uint8_t p[6], out[32];
        put16(p, S.stream_hz);
        p[2] = S.target_sysid;
        p[3] = S.target_compid;
        p[4] = ids[i];
        p[5] = 1;
        to_vehicle(out, mav_pack_v1(S.sysid, 190, 66, p, 6, out));
    }
}

static void stats_read(void)
{
    char buf[512];
    int n = read(0, buf, sizeof buf), i;
    if (n <= 0) {
        if (n == 0)
            S.stats_stdin = 0;         /* EOF: stop polling stdin */
        return;
    }
    for (i = 0; i < n; i++) {
        if (buf[i] == '\n') {
            stats_line[stats_len] = 0;
            stats_parse(stats_line);
            stats_len = 0;
        } else if (stats_len < (int)sizeof stats_line - 1) {
            stats_line[stats_len++] = buf[i];
        }
    }
}

/* ------------------------------------------------------------------ main */

static int parse_button(const char *spec)
{
    /* a.click_release=mode:5 */
    char name[32], ev[32];
    const char *dot = strchr(spec, '.'), *eq = strchr(spec, '=');
    int b, e;
    struct button_action *a;
    if (!dot || !eq || eq < dot || S.n_buttons >= MAX_BUTTONS)
        return -1;
    snprintf(name, sizeof name, "%.*s", (int)(dot - spec), spec);
    snprintf(ev, sizeof ev, "%.*s", (int)(eq - dot - 1), dot + 1);
    for (b = 0; b < 9 && strcasecmp(name, BUTTON_NAMES[b]); b++)
        ;
    for (e = 0; e < 9 && strcasecmp(ev, EVENT_NAMES[e]); e++)
        ;
    if (b == 9 || e == 9)
        return -1;
    a = &S.buttons[S.n_buttons++];
    a->button = b;
    a->event = e;
    snprintf(a->action, sizeof a->action, "%s", eq + 1);
    return 0;
}

static void usage(void)
{
    fprintf(stderr,
        "artoo_link " VERSION " - wfb-ng ground daemon for the stock 3DR Solo controller\n"
        "  --stm32 DEV            artoo STM32 UART (/dev/ttymxc1)\n"
        "  --rc HOST:PORT         SoloLink RC packets (wfb_tx RC stream input, 127.0.0.1:5005)\n"
        "  --mav-in PORT          vehicle MAVLink from wfb_rx (14600 on 127.0.0.1)\n"
        "  --mav-out HOST:PORT    vehicle MAVLink to wfb_tx (127.0.0.1:14551)\n"
        "  --gcs-port PORT        UDP port for ground stations (14550; QGC is found by broadcast)\n"
        "  --gcs-bcast HOST:PORT  broadcast until a GCS answers (10.1.1.255:14550), repeatable\n"
        "  --tcp PORT             TCP MAVLink server for Mission Planner (5760), 0 = off\n"
        "  --video-in PORT        RTP video from wfb_rx (5560 on 127.0.0.1)\n"
        "  --video-fwd HOST:PORT  copy video here, e.g. 127.0.0.1:5550 (stock app_streamer -> HDMI)\n"
        "  --video-gcs-port PORT  push video to every GCS on this port (5600), 0 = off\n"
        "  --rtsp PORT            RTSP server (8554): rtsp://<controller>:8554/solo, 0 = off\n"
        "  --shot TEXT            text in the artoo LCD top bar\n"
        "  --units metric|imperial\n"
        "  --shutdown CMD         run when the power button is held (\"poweroff\")\n"
        "  --button B.EVENT=ACT   e.g. a.click_release=mode:5 or b.hold=exec:/path, repeatable\n"
        "  --target-sysid N       autopilot sysid (1)\n"
        "  --stats-stdin          read wfb_rx stats (-l) on stdin for RSSI\n"
        "  --stream-hz N          request telemetry streams at N Hz while no GCS is connected (4), 0 = off\n"
        "  -v                     verbose\n");
    exit(2);
}

int main(int argc, char **argv)
{
    static const struct option opts[] = {
        {"stm32", 1, 0, 's'}, {"rc", 1, 0, 'r'}, {"mav-in", 1, 0, 'm'}, {"mav-out", 1, 0, 'M'},
        {"gcs-port", 1, 0, 'g'}, {"gcs-bcast", 1, 0, 'G'}, {"tcp", 1, 0, 't'},
        {"video-in", 1, 0, 'i'}, {"video-fwd", 1, 0, 'f'}, {"video-gcs-port", 1, 0, 'p'},
        {"rtsp", 1, 0, 'R'}, {"shot", 1, 0, 'S'}, {"units", 1, 0, 'u'}, {"shutdown", 1, 0, 'x'},
        {"button", 1, 0, 'b'}, {"target-sysid", 1, 0, 'T'}, {"stats-stdin", 0, 0, 'I'}, {"stream-hz", 1, 0, 'H'},
        {"help", 0, 0, 'h'}, {0, 0, 0, 0}};
    int o, i;
    double next_1hz = 0;

    memset(&S, 0, sizeof S);
    S.stm32_dev = "/dev/ttymxc1";
    S.stm32_baud = 115200;
    S.mav_in_port = 14600;
    parse_hostport("127.0.0.1:14551", &S.mav_out);
    parse_hostport("127.0.0.1:5005", &S.rc_dst);
    S.have_rc = 1;
    S.gcs_port = 14550;
    S.tcp_port = 5760;
    S.video_in_port = 5560;
    S.video_gcs_port = 5600;
    S.rtsp_port = 8554;
    S.shot = "wfb-ng";
    S.shutdown_cmd = "poweroff";
    S.sysid = 255;
    S.target_sysid = 1;
    S.target_compid = 1;
    S.stream_hz = 4;
    S.win_rssi = -128;

    while ((o = getopt_long(argc, argv, "vh", opts, NULL)) != -1) {
        switch (o) {
        case 's': S.stm32_dev = optarg; break;
        case 'r': if (parse_hostport(optarg, &S.rc_dst)) usage(); break;
        case 'm': S.mav_in_port = atoi(optarg); break;
        case 'M': if (parse_hostport(optarg, &S.mav_out)) usage(); break;
        case 'g': S.gcs_port = atoi(optarg); break;
        case 'G': if (S.n_bcast < MAX_FWD && !parse_hostport(optarg, &S.gcs_bcast[S.n_bcast])) S.n_bcast++; break;
        case 't': S.tcp_port = atoi(optarg); break;
        case 'i': S.video_in_port = atoi(optarg); break;
        case 'f': if (S.n_vfwd < MAX_FWD && !parse_hostport(optarg, &S.video_fwd[S.n_vfwd])) S.n_vfwd++; break;
        case 'p': S.video_gcs_port = atoi(optarg); break;
        case 'R': S.rtsp_port = atoi(optarg); break;
        case 'S': S.shot = optarg; break;
        case 'u': S.units = !strncmp(optarg, "imp", 3); break;
        case 'x': S.shutdown_cmd = optarg; break;
        case 'b': if (parse_button(optarg)) { fprintf(stderr, "bad --button %s\n", optarg); usage(); } break;
        case 'T': S.target_sysid = atoi(optarg); break;
        case 'I': S.stats_stdin = 1; break;
        case 'H': S.stream_hz = atoi(optarg); break;
        case 'v': verbose = 1; break;
        default: usage();
        }
    }

    signal(SIGPIPE, SIG_IGN);
    signal(SIGCHLD, SIG_IGN);
    srand(time(NULL) ^ getpid());
    for (i = 0; i < MAX_TCP; i++)
        S.tcp_clients[i] = -1;
    for (i = 0; i < MAX_RTSP; i++)
        S.rtsp[i].fd = -1;

    S.mav_fd = udp_socket("127.0.0.1", S.mav_in_port, 0);
    S.gcs_fd = S.gcs_port ? udp_socket("0.0.0.0", S.gcs_port, 1) : -1;
    S.tcp_fd = S.tcp_port ? tcp_listener(S.tcp_port) : -1;
    S.video_fd = S.video_in_port ? udp_socket("127.0.0.1", S.video_in_port, 0) : -1;
    S.vout_fd = udp_socket("0.0.0.0", 0, 0);
    S.rtsp_fd = S.rtsp_port ? tcp_listener(S.rtsp_port) : -1;
    if (S.mav_fd < 0 || S.vout_fd < 0)
        return 1;
    if (S.stats_stdin)
        fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);
    S.rc_lost = 1;
    logmsg("v" VERSION " started: stm32 %s, mav in :%d out %s:%d, gcs udp :%d tcp :%d, video in :%d rtsp :%d",
           S.stm32_dev, S.mav_in_port, inet_ntoa(S.mav_out.sin_addr), ntohs(S.mav_out.sin_port),
           S.gcs_port, S.tcp_port, S.video_in_port, S.rtsp_port);

    for (;;) {
        struct pollfd pf[16 + MAX_TCP + MAX_RTSP];
        int np = 0, idx_stm32 = -1, idx_mav, idx_gcs = -1, idx_tcp = -1, idx_vid = -1, idx_rtsp = -1, idx_in = -1;
        int idx_tc[MAX_TCP], idx_rc[MAX_RTSP];
        double t = now_s();

        if (stm32_fd < 0 && t - S.last_handshake > 1.0) {
            stm32_fd = open_serial(S.stm32_dev, S.stm32_baud);
            S.last_handshake = t;
            S.handshaken = 0;
        }

        if (t >= next_1hz) {
            int app;
            next_1hz = t + 1.0;
            /* first contact, or the STM32 went quiet (reset / reflash): (re)do the handshake */
            if (stm32_fd >= 0 && t - S.last_stm32_rx > 2.0 && t - S.last_handshake >= 2.0)
                S.handshaken = 0;
            if (stm32_fd >= 0 && !S.handshaken)
                stm32_handshake();
            if (!S.rc_lost && t - S.last_rc > 0.5) {
                logmsg("rc: no stick data (sticks invalid or STM32 silent) - drone pixrc failsafe will engage");
                S.rc_lost = 1;
            }
            app = n_live_peers() > 0;
            for (i = 0; i < MAX_TCP; i++)
                if (S.tcp_clients[i] >= 0)
                    app = 1;
            if (app != S.app_conn && stm32_fd >= 0) {
                uint8_t b = app;
                S.app_conn = app;
                stm32_send(M_SOLO_APP_CONNECTION, &b, 1);
            }
            send_heartbeat();
            link_stats_tick(t);
            if (S.stream_hz > 0 && t - S.last_vehicle < 3.0 && !app && t - S.last_streams_req >= 5.0) {
                request_streams();
                S.last_streams_req = t;
            }
            if (verbose && ((int)t % 30) == 0)
                logmsg("stats: rc=%llu video=%llu stm32 rx=%llu tx=%llu rssi=%d",
                       (unsigned long long)S.rc_frames, (unsigned long long)S.video_pkts,
                       (unsigned long long)stm32_rx_bytes, (unsigned long long)stm32_tx_bytes, S.rssi);
        }

        if (stm32_fd >= 0) { idx_stm32 = np; pf[np].fd = stm32_fd; pf[np++].events = POLLIN; }
        idx_mav = np; pf[np].fd = S.mav_fd; pf[np++].events = POLLIN;
        if (S.gcs_fd >= 0) { idx_gcs = np; pf[np].fd = S.gcs_fd; pf[np++].events = POLLIN; }
        if (S.tcp_fd >= 0) { idx_tcp = np; pf[np].fd = S.tcp_fd; pf[np++].events = POLLIN; }
        if (S.video_fd >= 0) { idx_vid = np; pf[np].fd = S.video_fd; pf[np++].events = POLLIN; }
        if (S.rtsp_fd >= 0) { idx_rtsp = np; pf[np].fd = S.rtsp_fd; pf[np++].events = POLLIN; }
        if (S.stats_stdin) { idx_in = np; pf[np].fd = 0; pf[np++].events = POLLIN; }
        for (i = 0; i < MAX_TCP; i++) {
            idx_tc[i] = -1;
            if (S.tcp_clients[i] >= 0) { idx_tc[i] = np; pf[np].fd = S.tcp_clients[i]; pf[np++].events = POLLIN; }
        }
        for (i = 0; i < MAX_RTSP; i++) {
            idx_rc[i] = -1;
            if (S.rtsp[i].fd >= 0) { idx_rc[i] = np; pf[np].fd = S.rtsp[i].fd; pf[np++].events = POLLIN; }
        }

        if (poll(pf, np, 100) < 0) {
            if (errno == EINTR)
                continue;
            logmsg("poll: %s", strerror(errno));
            return 1;
        }

        if (idx_stm32 >= 0 && (pf[idx_stm32].revents & (POLLERR | POLLHUP | POLLNVAL))) {
            logmsg("stm32: serial error, reopening");
            S.handshaken = 0;
            close(stm32_fd);
            stm32_fd = -1;
        } else if (idx_stm32 >= 0 && (pf[idx_stm32].revents & POLLIN)) {
            stm32_read();
        }
        if (pf[idx_mav].revents & POLLIN)
            vehicle_read();
        if (idx_gcs >= 0 && (pf[idx_gcs].revents & POLLIN))
            gcs_udp_read();
        if (idx_vid >= 0 && (pf[idx_vid].revents & POLLIN))
            video_read();
        if (idx_in >= 0 && (pf[idx_in].revents & (POLLIN | POLLHUP)))
            stats_read();
        if (idx_tcp >= 0 && (pf[idx_tcp].revents & POLLIN)) {
            int c = accept4(S.tcp_fd, NULL, NULL, SOCK_NONBLOCK);
            if (c >= 0) {
                int one = 1;
                setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
                for (i = 0; i < MAX_TCP && S.tcp_clients[i] >= 0; i++)
                    ;
                if (i < MAX_TCP) {
                    S.tcp_clients[i] = c;
                    S.tcp_parsers[i].len = 0;
                    logmsg("tcp gcs client connected");
                } else {
                    close(c);
                }
            }
        }
        for (i = 0; i < MAX_TCP; i++) {
            if (idx_tc[i] >= 0 && (pf[idx_tc[i]].revents & (POLLIN | POLLHUP | POLLERR))) {
                uint8_t buf[2048];
                int n = recv(S.tcp_clients[i], buf, sizeof buf, 0);
                if (n <= 0) {
                    logmsg("tcp gcs client gone");
                    close(S.tcp_clients[i]);
                    S.tcp_clients[i] = -1;
                } else {
                    S.last_gcs_rx = now_s();
                    mav_feed(&S.tcp_parsers[i], buf, n, on_gcs_frame, NULL);
                }
            }
        }
        if (idx_rtsp >= 0 && (pf[idx_rtsp].revents & POLLIN)) {
            int c = accept4(S.rtsp_fd, NULL, NULL, SOCK_NONBLOCK);
            if (c >= 0) {
                for (i = 0; i < MAX_RTSP && S.rtsp[i].fd >= 0; i++)
                    ;
                if (i < MAX_RTSP) {
                    memset(&S.rtsp[i], 0, sizeof S.rtsp[i]);
                    S.rtsp[i].fd = c;
                    logmsg("rtsp: client connected");
                } else {
                    close(c);
                }
            }
        }
        for (i = 0; i < MAX_RTSP; i++)
            if (idx_rc[i] >= 0 && S.rtsp[i].fd >= 0 && (pf[idx_rc[i]].revents & (POLLIN | POLLHUP | POLLERR)))
                rtsp_read(&S.rtsp[i]);
    }
}
