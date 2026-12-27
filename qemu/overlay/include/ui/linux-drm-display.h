/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef QEMU_LINUX_DRM_DISPLAY_H
#define QEMU_LINUX_DRM_DISPLAY_H

void linux_drm_display_init(void);
void linux_drm_display_cleanup(void);
bool nullisa_svga3_pt_handoff_activate(void);

#endif
