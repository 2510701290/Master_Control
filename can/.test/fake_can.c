#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <net/if.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <linux/can/raw.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/eventfd.h>

/*
 * LD_PRELOAD 测试垫片：本机没有 can0/vcan0（容器禁止 modprobe/ip link），
 * 用这对 eventfd 模拟"一条 CAN 总线"：
 *   - bind(SIOGIFINDEX 伪造) 不再走内核 AF_CAN（直接返回成功）
 *   - write() 进 socket 时把字节数写进 rx_efd -- 模拟回环
 *   - read()  时从 rx_efd 取走，返回上一次写进去的字节数
 *   - select() 时把 socket fd 映射到 rx_efd，保证 BUSY_POLL/SELECT 都能收
 * 只在 socket(AF_CAN) 拿到的 fd 上生效，不影响其它 fd。
 */
static int can_fd = -1, tx_efd = -1, rx_efd = -1, last_len = 0;
static unsigned char last_buf[80];

static int (*real_socket)(int, int, int);
static int (*real_bind)(int, const struct sockaddr*, socklen_t);
static int (*real_ioctl)(int, unsigned long, ...);
static ssize_t (*real_read)(int, void*, size_t);
static ssize_t (*real_write)(int, const void*, size_t);
static int (*real_select)(int, fd_set*, fd_set*, fd_set*, struct timeval*);

#define LOAD(name) if (!real_##name) real_##name = dlsym(RTLD_NEXT, #name)

static void init(void) {
    LOAD(socket); LOAD(bind); LOAD(ioctl); LOAD(read); LOAD(write); LOAD(select);
}

int socket(int domain, int type, int protocol) {
    init();
    int fd = real_socket(domain, type, protocol);
    if (domain == AF_CAN && fd >= 0) {
        can_fd  = fd;
        tx_efd  = eventfd(0, EFD_NONBLOCK);
        rx_efd  = eventfd(0, EFD_NONBLOCK);
    }
    return fd;
}

int bind(int fd, const struct sockaddr* addr, socklen_t len) {
    init();
    if (fd == can_fd && addr && addr->sa_family == AF_CAN) return 0;  // 假装绑上了
    return real_bind(fd, addr, len);
}

int ioctl(int fd, unsigned long req, ...) {
    init();
    va_list ap; va_start(ap, req); void* arg = va_arg(ap, void*); va_end(ap);
    if (fd == can_fd && req == SIOCGIFINDEX) {
        ((struct ifreq*)arg)->ifr_ifindex = 42;
        return 0;
    }
    return real_ioctl(fd, req, arg);
}

ssize_t write(int fd, const void* buf, size_t n) {
    init();
    if (fd == can_fd) {
        last_len = (int)n > 80 ? 80 : (int)n;
        memset(last_buf, 0, sizeof last_buf);
        memcpy(last_buf, buf, (size_t)last_len);
        uint64_t one = 1;
        (void)real_write(tx_efd, &one, sizeof(one));   // 记一次待收
        return (ssize_t)n;
    }
    return real_write(fd, buf, n);
}

ssize_t read(int fd, void* buf, size_t n) {
    init();
    if (fd == can_fd) {
        uint64_t v;
        if (real_read(tx_efd, &v, sizeof(v)) < 0) { errno = EAGAIN; return -1; }
        if ((size_t)last_len > n) last_len = (int)n;
        memcpy(buf, last_buf, (size_t)last_len);   // 原样回环：ID/数据都保留
        return last_len;
    }
    return real_read(fd, buf, n);
}

int select(int nfds, fd_set* r, fd_set* w, fd_set* e, struct timeval* t) {
    init();
    if (can_fd >= 0 && r && FD_ISSET(can_fd, r)) {
        FD_CLR(can_fd, r);
        FD_SET(rx_efd, r);
        int ret = real_select((nfds > rx_efd ? nfds : rx_efd + 1), r, w, e, t);
        FD_CLR(rx_efd, r);
        if (ret > 0 && FD_ISSET(rx_efd, r)) { FD_SET(can_fd, r); return 1; }
        return 0;
    }
    return real_select(nfds, r, w, e, t);
}
