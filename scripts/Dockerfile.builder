FROM alpine:3.21
ARG ALPINE_MIRROR=""
RUN if [ -n "$ALPINE_MIRROR" ]; then \
      sed -i "s|dl-cdn.alpinelinux.org|${ALPINE_MIRROR}|g" /etc/apk/repositories; \
    fi && \
    apk add --no-cache \
      build-base bc bison flex openssl-dev elfutils-dev bash \
      linux-headers perl python3 xz zstd cpio findutils diffutils \
      rsync kmod coreutils dosfstools mtools busybox-static \
      alsa-lib-dev libdrm-dev pkgconf clang lld llvm ccache curl \
      git patch meson samurai glib-dev glib-static pixman-dev pixman-static \
      libslirp-dev libpciaccess-dev ncurses-dev zlib-dev zlib-static util-linux-dev
