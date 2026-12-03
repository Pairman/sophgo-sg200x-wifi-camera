#define CAMERA_DIRTY_FILE "/tmp/wifi-camera-lifecycle-test-dirty"
#define main camera_server_main
#include "../camera_server.c"
#undef main
#include <assert.h>

static void marker(void) { int fd = open(CAMERA_DIRTY_FILE, O_CREAT | O_WRONLY, 0600); assert(fd >= 0); close(fd); }
static void reap(void) { for (int i = 0; i < 100 && g_preview_pid > 0; i++) { poll_children(); usleep(10000); } assert(g_preview_pid == -1); }
int main(void)
{
 unlink(CAMERA_DIRTY_FILE);
 marker();
 g_preview_pid = fork(); assert(g_preview_pid >= 0);
 if (!g_preview_pid) { usleep(100000); _exit(0); }
 g_preview_stopping = true;
 reap(); assert(!g_recovery_required); assert(access(CAMERA_DIRTY_FILE, F_OK) < 0);
 marker();
 g_preview_pid = fork(); assert(g_preview_pid >= 0);
 if (!g_preview_pid) _exit(1);
 reap(); assert(g_recovery_required); assert(access(CAMERA_DIRTY_FILE, F_OK) == 0);
 assert(camera_ready_for_operation() == 503); assert(start_preview() != 0);
 unlink(CAMERA_DIRTY_FILE);
 g_recovery_required = false;
 marker();
 g_preview_pid = fork(); assert(g_preview_pid >= 0);
 if (!g_preview_pid) { for (;;) pause(); }
 g_preview_stopping = true;
 g_preview_stop_started = time(NULL) - PREVIEW_STOP_TIMEOUT_MS / 1000;
 check_preview_stop(); assert(g_recovery_required); reap();
 assert(access(CAMERA_DIRTY_FILE, F_OK) == 0);
 int sockets[2]; assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
 reply_status(sockets[0]); shutdown(sockets[0], SHUT_WR);
 char response[4096]; ssize_t n = read(sockets[1], response, sizeof(response)-1);
 assert(n > 0); response[n] = 0;
 assert(strstr(response, "\"recovery_required\":true"));
 assert(strstr(response, "Reboot the device"));
 close(sockets[0]); close(sockets[1]);
 unlink(CAMERA_DIRTY_FILE);
 return 0;
}
