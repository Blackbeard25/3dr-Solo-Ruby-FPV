/*
 * serial_udp - minimal bidirectional serial <-> UDP forwarder.
 *
 * Replaces the stock SoloLink telem_forwarder on the Solo iMX6 (which wraps
 * downlink MAVLink in a 56 byte LinkPacket header only artoo understands).
 *
 *   serial_udp -d /dev/ttymxc1 -b 921600 -r \
 *              -l 14551 -t 127.0.0.1:14550
 *
 *   -d dev        serial device (Pixhawk TELEM on the Solo: /dev/ttymxc1)
 *   -b baud       57600 115200 230400 460800 500000 921600 1500000
 *   -r            enable RTS/CTS flow control (Solo: telemFlow=True)
 *   -l port       local UDP port to receive uplink datagrams on
 *   -t host:port  where serial data is sent (e.g. wfb_tx -u port)
 *   -g usec       gather serial bytes for up to usec before sending (default 2000)
 *
 * Static build: arm-linux-gnueabihf-gcc -static -O2 serial_udp.c -o serial_udp
 */
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static speed_t baud_const(long b)
{
    switch (b) {
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
#ifdef B460800
    case 460800: return B460800;
#endif
#ifdef B500000
    case 500000: return B500000;
#endif
#ifdef B921600
    case 921600: return B921600;
#endif
#ifdef B1500000
    case 1500000: return B1500000;
#endif
    default: return 0;
    }
}

static long long now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
}

static void usage(const char *p)
{
    fprintf(stderr, "usage: %s -d dev -b baud [-r] -l local_port -t host:port [-g gather_us]\n", p);
    exit(2);
}

int main(int argc, char **argv)
{
    const char *dev = NULL, *target = NULL;
    long baud = 921600;
    int rtscts = 0, lport = -1, opt;
    long gather_us = 2000;

    while ((opt = getopt(argc, argv, "d:b:rl:t:g:")) != -1) {
        switch (opt) {
        case 'd': dev = optarg; break;
        case 'b': baud = atol(optarg); break;
        case 'r': rtscts = 1; break;
        case 'l': lport = atoi(optarg); break;
        case 't': target = optarg; break;
        case 'g': gather_us = atol(optarg); break;
        default: usage(argv[0]);
        }
    }
    if (!dev || !target || lport < 0)
        usage(argv[0]);

    speed_t sp = baud_const(baud);
    if (!sp) {
        fprintf(stderr, "unsupported baud %ld\n", baud);
        return 2;
    }

    int sfd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (sfd < 0) {
        perror(dev);
        return 1;
    }
    struct termios tio;
    memset(&tio, 0, sizeof tio);
    tio.c_cflag = CS8 | CREAD | CLOCAL | (rtscts ? CRTSCTS : 0);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    cfsetispeed(&tio, sp);
    cfsetospeed(&tio, sp);
    if (tcsetattr(sfd, TCSANOW, &tio) < 0) {
        perror("tcsetattr");
        return 1;
    }
    tcflush(sfd, TCIOFLUSH);

    char host[64];
    const char *colon = strrchr(target, ':');
    if (!colon || (size_t)(colon - target) >= sizeof host)
        usage(argv[0]);
    memcpy(host, target, colon - target);
    host[colon - target] = 0;

    struct sockaddr_in dst;
    memset(&dst, 0, sizeof dst);
    dst.sin_family = AF_INET;
    dst.sin_port = htons(atoi(colon + 1));
    if (inet_pton(AF_INET, host, &dst.sin_addr) != 1)
        usage(argv[0]);

    int ufd = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in me;
    memset(&me, 0, sizeof me);
    me.sin_family = AF_INET;
    me.sin_port = htons(lport);
    me.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(ufd, (struct sockaddr *)&me, sizeof me) < 0) {
        perror("bind");
        return 1;
    }

    unsigned char sbuf[1400], ubuf[2048];
    size_t slen = 0;
    long long first_byte = 0;

    for (;;) {
        struct pollfd p[2] = { { sfd, POLLIN, 0 }, { ufd, POLLIN, 0 } };
        int timeout = -1;
        if (slen) {
            long long left = first_byte + gather_us - now_us();
            timeout = left > 0 ? (int)((left + 999) / 1000) : 0;
        }
        if (poll(p, 2, timeout) < 0 && errno != EINTR) {
            perror("poll");
            return 1;
        }
        if (p[0].revents & POLLIN) {
            ssize_t n = read(sfd, sbuf + slen, sizeof sbuf - slen);
            if (n > 0) {
                if (!slen)
                    first_byte = now_us();
                slen += n;
            }
        }
        if (slen && (slen >= sizeof sbuf - 64 || now_us() - first_byte >= gather_us)) {
            sendto(ufd, sbuf, slen, 0, (struct sockaddr *)&dst, sizeof dst);
            slen = 0;
        }
        if (p[1].revents & POLLIN) {
            ssize_t n = recv(ufd, ubuf, sizeof ubuf, 0);
            if (n > 0) {
                ssize_t off = 0;
                while (off < n) {
                    ssize_t w = write(sfd, ubuf + off, n - off);
                    if (w > 0)
                        off += w;
                    else if (errno == EAGAIN)
                        usleep(500);
                    else
                        break;
                }
            }
        }
    }
}
