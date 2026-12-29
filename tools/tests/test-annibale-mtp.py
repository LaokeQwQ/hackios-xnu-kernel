#!/usr/bin/env python3
"""Host ASan+UBSan tests for annibale_usb_mtp.h & annibale_mtpd full /private/var/mobile browsing."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
KERNEL_ANN = ROOT / "xnu/files/bsd/dev/annibale"
SERVICES_DIR = ROOT.parent / "hackios-xnu-userland/userland/src/services"

TEST_C = r"""
#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE 1
#define _XOPEN_SOURCE 700
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define ANNMTP_HOST_TEST 1
#include "annibale_usb_mtp.h"

#define ANNMTPD_HOST_TEST 1
#include "annibale_mtpd.h"
#include "annibale_mtpd_fs.inc"
#include "annibale_mtpd_ops.inc"
#include "annibale_mtpd_props.inc"

/* Include watcher-stub + init_ctx + step from annibale_mtpd.c via mock transport. */
struct mock_pipe {
    uint8_t rx[65536];
    size_t rx_len, rx_off;
    uint8_t tx[65536];
    size_t tx_len;
};

static ssize_t mock_read(void *v, void *buf, size_t len) {
    struct mock_pipe *p = (struct mock_pipe *)v;
    if (p->rx_off >= p->rx_len) return 0;
    size_t n = p->rx_len - p->rx_off;
    if (n > len) n = len;
    memcpy(buf, p->rx + p->rx_off, n);
    p->rx_off += n;
    return (ssize_t)n;
}

static ssize_t mock_write(void *v, const void *buf, size_t len) {
    struct mock_pipe *p = (struct mock_pipe *)v;
    assert(p->tx_len + len <= sizeof(p->tx));
    memcpy(p->tx + p->tx_len, buf, len);
    p->tx_len += len;
    return (ssize_t)len;
}

static void push_cmd(struct mock_pipe *p, uint16_t code, uint32_t txid,
                     const uint32_t *params, uint32_t nparams) {
    uint32_t len = 12u + nparams * 4u;
    p->rx_off = 0;
    p->rx_len = len;
    p->tx_len = 0;
    wr_le32(p->rx + 0, len);
    wr_le16(p->rx + 4, MTP_CONTAINER_CMD);
    wr_le16(p->rx + 6, code);
    wr_le32(p->rx + 8, txid);
    for (uint32_t i = 0; i < nparams; i++) {
        wr_le32(p->rx + 12u + i * 4u, params[i]);
    }
}

static void mtpd_watcher_kick(struct mtpd_ctx *ctx) { (void)ctx; }

int main(int argc, char **argv) {
    assert(argc == 2);
    const char *base = argv[1];

    /* 1. Kernel wait & telemetry pure helpers. */
    assert(!annmtp_read_should_skip_wait(1, 1, 0, 1, 1, 1, 0, 0));
    assert(annmtp_read_should_skip_wait(2, 1, 0, 1, 1, 1, 0, 0));
    assert(annmtp_read_should_skip_wait(1, 1, 64, 1, 1, 1, 0, 0));
    assert(annmtp_write_should_skip_wait(1, 1, 512, 1, 1, 1, 1, 0, 0));
    assert(!annmtp_write_should_skip_wait(1, 1, 0, 1, 1, 1, 1, 0, 0));
    assert(annmtp_tx_sync_should_skip_wait(1, 1, 1, 1, 1, 1, 1, 0, 0));
    assert(annmtp_clamp_sync_timeout_ms(0) == ANNMTP_TX_SYNC_DEFAULT_MS);
    assert(annmtp_clamp_sync_timeout_ms(999999) == ANNMTP_TX_SYNC_MAX_MS);
    assert(!annmtp_flags_need_exclusive(0, 0x3));
    assert(annmtp_flags_need_exclusive(0x1, 0x3));

    /* 2. Sandbox path traversal & symlink guards. */
    assert(!mtpd_validate_filename(".."));
    assert(!mtpd_validate_filename("a/b"));
    assert(!mtpd_validate_filename("a\\b"));
    assert(mtpd_validate_filename("hello.txt"));
    assert(!mtpd_path_within_root("/etc/passwd", "/"));

    /* 3. Set up synthetic /private/var/mobile hierarchy. */
    char mobile_dir[PATH_MAX], dcim_dir[PATH_MAX], dl_dir[PATH_MAX];
    char file_path[PATH_MAX + 64], link_path[PATH_MAX + 64];
    snprintf(mobile_dir, sizeof(mobile_dir), "%s/mobile", base);
    snprintf(dcim_dir, sizeof(dcim_dir), "%s/mobile/Media/DCIM", base);
    snprintf(dl_dir, sizeof(dl_dir), "%s/mobile/Media/Downloads", base);
    mkdir(mobile_dir, 0755);
    char media_dir[PATH_MAX];
    snprintf(media_dir, sizeof(media_dir), "%s/mobile/Media", base);
    mkdir(media_dir, 0755);
    mkdir(dcim_dir, 0755);
    mkdir(dl_dir, 0755);

    snprintf(file_path, sizeof(file_path), "%s/note.txt", mobile_dir);
    FILE *fp = fopen(file_path, "wb");
    assert(fp != NULL);
    fputs("mobile-root-visible", fp);
    fclose(fp);

    /* Symlink escaping root must be ignored. */
    snprintf(link_path, sizeof(link_path), "%s/escape_link", mobile_dir);
    assert(symlink("/etc/hosts", link_path) == 0);

    struct mock_pipe pipe = {0};
    struct mtpd_transport io = {
        .ctx = &pipe,
        .read_fn = mock_read,
        .write_fn = mock_write,
    };
    struct mtpd_ctx *ctx = (struct mtpd_ctx *)calloc(1, sizeof(*ctx));
    assert(ctx != NULL);
    assert(pthread_mutex_init(&ctx->lock, NULL) == 0);
    ctx->lock_init = 1;
    ctx->io = io;
    ctx->max_packet = 512;
    ctx->storages[0].id = MTP_STORAGE_MOBILE;
    snprintf(ctx->storages[0].root_cfg, sizeof(ctx->storages[0].root_cfg), "%s", mobile_dir);
    ctx->storages[1].id = MTP_STORAGE_DCIM;
    snprintf(ctx->storages[1].root_cfg, sizeof(ctx->storages[1].root_cfg), "%s", dcim_dir);
    ctx->storages[2].id = MTP_STORAGE_DOWNLOADS;
    snprintf(ctx->storages[2].root_cfg, sizeof(ctx->storages[2].root_cfg), "%s", dl_dir);
    mtpd_refresh_storage_roots(ctx);

    assert(ctx->storages[0].root_ready == 1);
    ctx->session_open = 1;
    ctx->session_id = 1;

    /* 4. GetStorageIDs includes MTP_STORAGE_MOBILE (0x00010001). */
    push_cmd(&pipe, MTP_OP_GET_STORAGE_IDS, 1, NULL, 0);
    assert(handle_get_storage_ids(ctx, 1) == 0);
    uint32_t sid_count = rd_le32(pipe.tx + 12);
    assert(sid_count == 3);
    assert(rd_le32(pipe.tx + 16) == MTP_STORAGE_MOBILE);

    /* 5. Scan mobile root: note.txt & Media visible, escape_link excluded. */
    mtpd_ensure_scanned(ctx, MTP_STORAGE_MOBILE, 0u, false);
    bool found_note = false, found_link = false;
    for (uint32_t i = 0; i < ctx->obj_count; i++) {
        if (strcmp(ctx->objs[i].name, "note.txt") == 0) found_note = true;
        if (strcmp(ctx->objs[i].name, "escape_link") == 0) found_link = true;
    }
    assert(found_note && !found_link);

    pthread_mutex_destroy(&ctx->lock);
    for (uint32_t i = 0; i < ctx->obj_count; i++) {
        free(ctx->objs[i].name);
        free(ctx->objs[i].full_path);
    }
    free(ctx->objs);
    free(ctx);
    puts("PASS: annibale USB MTP & full /private/var/mobile ASan+UBSan tests passed");
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="ann-mtp-") as directory:
        d = Path(directory)
        cfile = d / "test_mtp.c"
        binary = d / "test_mtp"
        cfile.write_text(TEST_C)
        subprocess.run(
            [
                os.environ.get("CC", "cc"),
                "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                "-fsanitize=address,undefined",
                f"-I{KERNEL_ANN}", f"-I{SERVICES_DIR}",
                str(cfile), "-pthread", "-o", str(binary),
            ],
            check=True,
        )
        subprocess.run([str(binary), str(d)], check=True)


if __name__ == "__main__":
    main()
