// C++ port of tools/ser_bridge.py: TCP <-> serial bridge (one client at a time) for pyserial socket:// URLs.
// One thread blocks in poll() on both ends, so it uses no CPU while idle (the Python one woke every 5 ms).
//
//   ser_bridge /dev/ttyACM0 1000000 5555        (PC: socket://<pi>:5555)
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cerrno>
#include <cstring>

static speed_t baud_const(long b) {
  switch (b) {
    case 9600: return B9600;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 500000: return B500000;
    case 921600: return B921600;
    case 1000000: return B1000000;
    case 2000000: return B2000000;
    case 3000000: return B3000000;
    case 4000000: return B4000000;
  }
  fprintf(stderr, "unsupported baud %ld\n", b);
  exit(1);
}

static bool write_all(int fd, const char *p, ssize_t n) {
  while (n > 0) {
    ssize_t w = write(fd, p, n);
    if (w < 0) {
      if (errno == EINTR || errno == EAGAIN) continue;
      return false;
    }
    p += w;
    n -= w;
  }
  return true;
}

int main(int argc, char **argv) {
  if (argc != 4) {
    fprintf(stderr, "usage: %s <dev> <baud> <tcp port>\n", argv[0]);
    return 1;
  }
  int ser = open(argv[1], O_RDWR | O_NOCTTY);
  if (ser < 0) { perror(argv[1]); return 1; }
  termios tio{};
  tcgetattr(ser, &tio);
  cfmakeraw(&tio);
  speed_t sp = baud_const(atol(argv[2]));
  cfsetispeed(&tio, sp);
  cfsetospeed(&tio, sp);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  tcsetattr(ser, TCSANOW, &tio);

  int srv = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = INADDR_ANY;
  addr.sin_port = htons(atoi(argv[3]));
  if (bind(srv, (sockaddr *)&addr, sizeof addr) < 0 || listen(srv, 1) < 0) { perror("bind"); return 1; }
  printf("bridge %s@%s on tcp %s\n", argv[1], argv[2], argv[3]);
  fflush(stdout);
  char buf[4096];
  for (;;) {
    sockaddr_in cli{};
    socklen_t len = sizeof cli;
    int conn = accept(srv, (sockaddr *)&cli, &len);
    if (conn < 0) continue;
    setsockopt(conn, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    printf("client ('%s', %d)\n", inet_ntoa(cli.sin_addr), ntohs(cli.sin_port));
    fflush(stdout);
    pollfd fds[2] = {{ser, POLLIN, 0}, {conn, POLLIN, 0}};
    for (bool alive = true; alive;) {
      if (poll(fds, 2, -1) < 0) {
        if (errno == EINTR) continue;
        break;
      }
      if (fds[0].revents & POLLIN) {
        ssize_t n = read(ser, buf, sizeof buf);
        if (n > 0 && !write_all(conn, buf, n)) alive = false;
      }
      if (fds[1].revents & (POLLIN | POLLHUP | POLLERR)) {
        ssize_t n = recv(conn, buf, sizeof buf, 0);
        if (n <= 0 || !write_all(ser, buf, n)) alive = false;
      }
    }
    close(conn);
    tcflush(ser, TCIFLUSH);
    printf("client gone\n");
    fflush(stdout);
  }
}
