# Platform configuration for ADCAM SDK
# Sets platform-specific variables for generating platform_config.h

message(STATUS "Platform configuration: NVIDIA=${NVIDIA}, RPI=${RPI}, NXP=${NXP}, WSL2=${WSL2}, WITH_GMSL=${WITH_GMSL}")

# ADSD3500 transport defaults; -1 means "not configured, leave the chip default"
set(PLATFORM_MIPI_OUTPUT_SPEED -1)
set(PLATFORM_DESKEW_ENABLED -1)
# RGB FSYNC output from the ADSD3500 (high time in us); -1 = SDK leaves it off
set(PLATFORM_RGB_FSYNC_HIGH_TIME_US -1)
# Whether the module carries an RGBD calibration (0x30) the SDK should read
set(PLATFORM_READ_RGBD_CALIBRATION 1)
# Where the RGB camera puts its GW5 embedded data in each V4L2 buffer:
# 0 = not delivered, 1 = line before the image, 2 = line after the image
set(PLATFORM_RGB_EMBEDDED_DATA 0)
# Mounting: ToF frame rotation direction when rotation is enabled
# (0 = 90 deg clockwise, 1 = 90 deg counter-clockwise), and whether RGB frames
# are rotated 180 deg by default (rgbRotate180 in the camera JSON overrides)
set(PLATFORM_TOF_ROTATE_CCW 0)
set(PLATFORM_RGB_ROTATE_180 0)

if(NVIDIA)
    set(PLATFORM_NAME "NVIDIA Jetson Orin Nano")
    set(PLATFORM_CAPTURE_DEVICE "vi-output, adsd3500")
    set(PLATFORM_VIDEO_PREFIX "vi-output")
    set(PLATFORM_MEDIA_CONTROLLER "/dev/media")
    set(PLATFORM_RESET_GPIO "PAC.00")
    set(PLATFORM_RESET_GPIO_PIN 0)  # Not used for NVIDIA (uses named GPIO)
    set(PLATFORM_RESET_PULSE_US 100000)   # 100ms low pulse
    set(PLATFORM_RESET_DELAY_US 2000000) # 2s default delay
    set(PLATFORM_MIPI_OUTPUT_SPEED 1)    # 2.5 Gbps
    set(PLATFORM_DESKEW_ENABLED 1)
    if(WITH_GMSL)
        # Camera behind a MAX96723A/MAX96726A GMSL3 link: PAC.00 is the GMSL
        # power enable there, the ADSD3500 reset is TOFISP_RST_L (PP.01), and
        # the deserializer is configured for 1.5 Gbps/lane without deskew.
        # The RGB ISP runs slave firmware triggered by the ADSD3500 FSYNC
        # (FW 8.3.0+, 4 ms high time), and the module has no RGBD calibration.
        # Its GW5 embedded data arrives as the line after the image.
        # The module is mounted so the ToF frame needs 90 deg CCW and the RGB
        # frame 180 deg to be upright.
        set(PLATFORM_NAME "NVIDIA Jetson Orin Nano (GMSL3)")
        set(PLATFORM_RESET_GPIO "PP.01")
        set(PLATFORM_MIPI_OUTPUT_SPEED 3) # 1.5 Gbps
        set(PLATFORM_DESKEW_ENABLED 0)
        set(PLATFORM_RGB_FSYNC_HIGH_TIME_US 4000)
        set(PLATFORM_READ_RGBD_CALIBRATION 0)
        set(PLATFORM_RGB_EMBEDDED_DATA 2)
        set(PLATFORM_TOF_ROTATE_CCW 1)
        set(PLATFORM_RGB_ROTATE_180 1)
        message(STATUS "Configured for NVIDIA Jetson platform (GMSL3)")
    else()
        message(STATUS "Configured for NVIDIA Jetson platform")
    endif()
    
elseif(RPI)
    set(PLATFORM_NAME "Raspberry Pi 5")
    set(PLATFORM_CAPTURE_DEVICE "rp1-cfe")
    set(PLATFORM_VIDEO_PREFIX "rp1-cfe")
    set(PLATFORM_MEDIA_CONTROLLER "/dev/media")
    set(PLATFORM_RESET_GPIO "")  # Empty - will be resolved dynamically from debugfs
    set(PLATFORM_RESET_GPIO_PIN 34)   # Physical pin number for debugfs lookup
    set(PLATFORM_RESET_PULSE_US 100000)  # 100ms low pulse
    set(PLATFORM_RESET_DELAY_US 2000000) # 2s default delay
    message(STATUS "Configured for Raspberry Pi platform ")
    
elseif(NXP)
    set(PLATFORM_NAME "NXP i.MX 8")
    set(PLATFORM_CAPTURE_DEVICE "mxc")
    set(PLATFORM_VIDEO_PREFIX "mxc_isi")
    set(PLATFORM_MEDIA_CONTROLLER "/dev/media")
    set(PLATFORM_RESET_GPIO "122") 
    set(PLATFORM_RESET_GPIO_PIN 0)    # Not used for NXP
    set(PLATFORM_RESET_PULSE_US 1000000) # 1s low pulse
    set(PLATFORM_RESET_DELAY_US 7000000) # 7s default delay
    message(STATUS "Configured for NXP i.MX platform ")
    
elseif(WSL2)
    set(PLATFORM_NAME "Windows Subsystem for Linux 2 (WSL2)")
    set(PLATFORM_CAPTURE_DEVICE "")  # Host/development build - not connected to physical hardware
    set(PLATFORM_VIDEO_PREFIX "")
    set(PLATFORM_MEDIA_CONTROLLER "")
    set(PLATFORM_RESET_GPIO "")
    set(PLATFORM_RESET_GPIO_PIN 0)
    set(PLATFORM_RESET_PULSE_US 0)
    set(PLATFORM_RESET_DELAY_US 0)
    message(STATUS "Configured for WSL2 development environment")
    
else()
    message(WARNING  "No platform defined - assuming host.")
endif()

if(WITH_GMSL AND NOT NVIDIA)
    message(WARNING "WITH_GMSL is only supported on NVIDIA Jetson; ignored.")
endif()

# Generate platform_config.h from template
# Note: When included from libaditof/sdk/CMakeLists.txt, CMAKE_CURRENT_BINARY_DIR = build/libaditof/sdk
configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/src/platform/platform_config.h.in
    ${CMAKE_CURRENT_BINARY_DIR}/platform_config.h
    @ONLY
)

# Add ADITOF_ON_TARGET compile definition for all target platforms
if(ON_TARGET)
    add_compile_definitions(ADITOF_ON_TARGET=1)
endif()
