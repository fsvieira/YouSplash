# Qt pin: QT_VERSION in packaging/versions.env (keep in sync with
# .github/workflows/release.yml so both release artefacts use the same Qt).
FROM docker.io/dalogik/qt-docker:qt6.12.0-win64-mingw

# Vulkan headers (portable across platforms) + glslangValidator (native Linux ELF,
# runs inside the container to produce portable SPIR-V) + an empty import archive
# so CMake's find_package(Vulkan) succeeds. The app never links Vulkan symbols
# (all calls go through QVulkanFunctions), so an empty archive is enough.
RUN apt-get update \
 && apt-get install -y --no-install-recommends libvulkan-dev glslang-tools binutils \
 && mkdir -p /opt/vulkan/include /opt/vulkan/lib \
 && cp -r /usr/include/vulkan /opt/vulkan/include/ \
 && cp -r /usr/include/vk_video /opt/vulkan/include/ \
 && ar rcs /opt/vulkan/lib/libvulkan.a \
 && rm -rf /var/lib/apt/lists/*

ENV VULKAN_SDK=/opt/vulkan