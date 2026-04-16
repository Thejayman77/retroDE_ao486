// ============================================================================
// ao486_loader - Scaffold control utility for the RetroDE ao486 bridge
// ============================================================================
// Usage examples:
//   sudo ./ao486_loader --status
//   sudo ./ao486_loader --reset
//   sudo ./ao486_loader --release --video=on --audio=on
//   sudo ./ao486_loader --reset \
//       --arena-base=0x30000000 --arena-size=32M \
//       --lowmem=0x0:640K --himem=0x100000:31M \
//       --load-bios=/path/to/bios.bin \
//       --lpddr=on --layout-valid=on \
//       --video=on --audio=on --mark-loaded --release
//
// Build:
//   aarch64-linux-gnu-gcc -O2 -static -o ao486_loader software/ao486_loader.c
// ============================================================================

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <dirent.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <sys/poll.h>
#include <unistd.h>
#include <linux/input.h>
#include <time.h>
#include <strings.h>

#define HPS2FPGA_BASE        0x40000000
#define BRIDGE_SPAN          0x200000

#define CORE_ID_OFF          0x000
#define ABI_VERSION_OFF      0x004
#define CORE_STATUS_OFF      0x008
#define CORE_CAPS_OFF        0x00C
#define CORE_CTRL_OFF        0x010
#define CFG0_OFF             0x020
#define CFG1_OFF             0x024
#define INPUT_P1_OFF         0x040
#define INPUT_P2_OFF         0x044
#define INPUT_P1_RAW_OFF     0x048
#define KBD_DATA_OFF         0x04C
#define KBD_STATUS_OFF       0x050
#define MOUSE_DATA_OFF       0x054
#define MOUSE_DBG_OFF        0x058
#define VIDEO_STATUS_OFF     0x060
#define CONFIG_ECHO_OFF      0x064
#define LPDDR_FLAGS_OFF      0x068
#define MEM_STATUS_OFF       0x06C
#define MEM_SERVICE_STATUS_OFF 0x070
#define MEM_REQ_COUNT_OFF    0x074
#define MEM_CPL_COUNT_OFF    0x078
#define MEM_SVC_ERR_OFF      0x07C
#define LPDDR_BASE_LO_OFF    0x080
#define LPDDR_BASE_HI_OFF    0x084
#define LPDDR_SIZE_OFF       0x088
#define LOWMEM_OFF_OFF       0x090
#define LOWMEM_SIZE_OFF      0x094
#define HIMEM_OFF_OFF        0x098
#define HIMEM_SIZE_OFF       0x09C
#define BIOS_OFF_OFF         0x0A0
#define BIOS_SIZE_OFF        0x0A4
#define VGABIOS_OFF_OFF      0x0A8
#define VGABIOS_SIZE_OFF     0x0AC
#define BOOTBLOB_OFF_OFF     0x0B0
#define BOOTBLOB_SIZE_OFF    0x0B4
#define LOWMEM_ABS_LO_OFF    0x0C0
#define LOWMEM_ABS_HI_OFF    0x0C4
#define HIMEM_ABS_LO_OFF     0x0C8
#define HIMEM_ABS_HI_OFF     0x0CC
#define BIOS_ABS_LO_OFF      0x0D0
#define BIOS_ABS_HI_OFF      0x0D4
#define VGABIOS_ABS_LO_OFF   0x0D8
#define VGABIOS_ABS_HI_OFF   0x0DC
#define BOOTBLOB_ABS_LO_OFF  0x0E0
#define BOOTBLOB_ABS_HI_OFF  0x0E4
#define MEM_ERROR_OFF        0x0E8
#define LOADER_ADDR_OFF      0x100
#define LOADER_DATA_OFF      0x104
#define LOADER_STATUS_OFF    0x108
#define LOADER_RD_TRIG_OFF   0x10C
#define LOADER_RD_DATA_OFF   0x110

// OSD registers (0x400-0x414)
#define OSD_CTRL_OFF         0x400
#define OSD_STATUS_OFF       0x404
#define OSD_TRIGGER_OFF      0x408
#define OSD_CFG0_OFF         0x410
#define OSD_CFG1_OFF         0x414
#define OSD_TILE_OFF         0x1000

#define OSD_CTRL_ENABLE      (1u << 0)
#define OSD_CTRL_FORCE_OPEN  (1u << 2)
#define OSD_CTRL_FORCE_CLOSE (1u << 3)
#define OSD_CTRL_INPUT_LOCK  (1u << 4)

#define OSD_TRIG_ACTION      (1u << 4)
#define OSD_TRIG_BACK        (1u << 5)
#define OSD_TRIG_SCROLL_DOWN (1u << 6)
#define OSD_TRIG_SCROLL_UP   (1u << 7)
#define OSD_TRIG_ROW_SHIFT   8
#define OSD_TRIG_ROW_MASK    0x1F00

// CGA color indices
#define CGA_BLACK        0
#define CGA_BLUE         1
#define CGA_GREEN        2
#define CGA_CYAN         3
#define CGA_RED          4
#define CGA_MAGENTA      5
#define CGA_BROWN        6
#define CGA_LGRAY        7
#define CGA_DGRAY        8
#define CGA_LBLUE        9
#define CGA_LGREEN       10
#define CGA_LCYAN        11
#define CGA_LRED         12
#define CGA_LMAGENTA     13
#define CGA_YELLOW       14
#define CGA_WHITE        15

// OSD character cell helpers
// Attribute byte: [7]=transparent_bg, [6:4]=bg_color(0-7), [3:0]=fg_color(0-15)
#define ATTR(fg, bg, transp) \
    (uint8_t)(((transp) << 7) | (((bg) & 7) << 4) | ((fg) & 0xF))
#define CELL(ch, fg, bg, transp) \
    (uint16_t)((ATTR(fg, bg, transp) << 8) | (uint8_t)(ch))

// Box-drawing characters (CP437)
#define DBOX_TL   0xC9
#define DBOX_TR   0xBB
#define DBOX_BL   0xC8
#define DBOX_BR   0xBC
#define DBOX_H    0xCD
#define DBOX_V    0xBA
#define BOX_H     0xC4
#define BOX_V     0xB3
#define DBOX_LT   0xCC   // left T-junction
#define DBOX_RT   0xB9   // right T-junction
#define ARROW_R   0x10   // right-pointing triangle

// Gamepad button bitmap (SNES-style, matches osd_menu_fsm)
#define JOY_RIGHT   (1u << 0)
#define JOY_LEFT    (1u << 1)
#define JOY_DOWN    (1u << 2)
#define JOY_UP      (1u << 3)
#define JOY_START   (1u << 4)
#define JOY_SELECT  (1u << 5)
#define JOY_Y       (1u << 6)
#define JOY_B       (1u << 7)
#define JOY_X       (1u << 8)
#define JOY_A       (1u << 9)
#define JOY_L       (1u << 10)
#define JOY_R       (1u << 11)
#define JOY_OSD     (1u << 16)

// OSD menu layout — dynamically sized per resolution.
// Scale factor: 2× at 720p, 3× at 1080p (cell = 8*scale pixels).
// Menu structure: title (row 1), separator (row 2), then 11 contiguous
// menu items starting at OSD_FIRST_ROW through OSD_LAST_ROW.
#define OSD_FIRST_ROW   3
#define OSD_LAST_ROW    13
#define OSD_MENU_COUNT  11
#define OSD_LABEL_WIDTH 14    // fixed column width for labels (right-padded)

// Scale factor encoding for CFG0[7:6]: 0→2×, 1→3×, 2→4×
#define OSD_SCALE_ENC(s) ((s) - 2)

// Per-resolution OSD dimensions
// 720p:  1280×720,  scale 2, cell 16px → 40×15 chars centered
// 1080p: 1920×1080, scale 3, cell 24px → 40×15 chars centered
static void osd_get_dimensions(int video_mode, int *cols, int *rows,
                                int *x_chars, int *y_chars, int *scale)
{
    int h_active, v_active, cell;
    switch (video_mode) {
    case 0:  h_active = 1280; v_active = 720;  *scale = 2; break;  // 720p: 2×
    default: h_active = 1920; v_active = 1080; *scale = 3; break;  // 1080p: 3×
    }
    cell = 8 * (*scale);
    *cols = 40;  // same logical grid at both resolutions
    *rows = OSD_LAST_ROW + 1 + 1;  // menu rows + bottom border
    *x_chars = (h_active - *cols * cell) / (2 * cell);
    *y_chars = (v_active - *rows * cell) / (2 * cell);
}

// IDE management registers (0x200-0x210)
#define MGMT_ADDR_OFF        0x200
#define MGMT_WDATA_TRIG_OFF  0x204
#define MGMT_STATUS_OFF      0x208
#define MGMT_RD_TRIG_OFF     0x20C
#define MGMT_RDATA_OFF       0x210

#define FRAME_CNT_OFF        0x300
#define AUDIO_CNT_OFF        0x304
#define BRIDGE_REQ_CNT_OFF   0x320
#define BRIDGE_DONE_CNT_OFF  0x324
#define BRIDGE_STATE_OFF     0x328
#define CPU_RESET_DIAG_OFF   0x32C
#define CPU_RD_CNT_OFF       0x330
#define CPU_WE_CNT_OFF       0x334
#define CPU_FIRST_ADDR_OFF   0x338
#define CPU_PIPELINE_OFF     0x33C
#define CPU_PF_DETAIL_OFF    0x340
#define VGA_CAPTURE_OFF      0x344
#define VGA_ENGINE_OFF       0x348
#define ARB_GRANT_OFF        0x34C
#define FDD_DEBUG_OFF        0x350
#define DMA_DEBUG_OFF        0x354
#define DMA_CUR_OFF          0x358
#define DMA_BASE_OFF         0x35C
#define DMA_CFG_OFF          0x360
#define DMA_TRACE0_OFF       0x364
#define DMA_TRACE1_OFF       0x368
#define DMA_TRACE2_OFF       0x36C
#define DMA_TRACE3_OFF       0x370
#define DMA1_DEBUG_OFF       0x3C0
#define DMA1_CUR_OFF         0x3C4
#define DMA1_BASE_OFF        0x3C8
#define DMA1_CFG_OFF         0x3CC
#define DSP_STATE_OFF        0x3D0
#define DSP_DMA_OFF          0x3D4
#define SCALER_STATE_OFF     0x3D8
#define SMC_DEBUG_OFF        0x374
#define CPU_SPEED_OFF        0x028
#define VIDEO_MODE_OFF       0x030
#define CPU_CLK_RATE_OFF     0x02C
#define PLL_RAW_ADDR_OFF     0x390
#define PLL_RAW_DATA_OFF     0x394
#define PLL_RAW_WR_TRIG_OFF  0x398
#define PLL_RAW_RD_TRIG_OFF  0x39C
#define PLL_STREAM_0_OFF     0x3A0
#define PLL_STREAM_1_OFF     0x3A4
#define PLL_STREAM_2_OFF     0x3A8
#define PLL_STREAM_3_OFF     0x3AC
#define PLL_DBG_WR_INFO_OFF  0x3B0
#define PLL_DBG_WR_DATA_LO_OFF 0x3B4
#define PLL_DBG_WR_DATA_HI_OFF 0x3B8
#define UD_DECODER_OFF       0x378
#define EXC_LAST_OFF         0x37C
#define BRANCH_04F0_OFF      0x380
#define LAST_BRANCH_OFF      0x384

// IDE management address encoding
#define IDE0_REG(r)          (0xF000 | (r))
#define IDE1_REG(r)          (0xF100 | (r))

// Channel-generic IDE management
#define IDE_PRIMARY          0xF000   // primary channel (HDDs)
#define IDE_SECONDARY        0xF100   // secondary channel (CD-ROM)
#define IDE_CH_REG(ch, r)    ((ch) | (r))
#define FDD0_REG(r)          (0xF200 | (r))
#define FDD1_REG(r)          (0xF280 | (r))

// RTC/CMOS management address encoding (system.v: mgmt_rtc_cs = addr[15:8]==0xF4)
#define RTC_REG(r)           (0xF400 | (r))

// IDE request codes (from ide.v request[2:0])
#define IDE_REQ_IDLE         0
#define IDE_REQ_NEW_CMD      4
#define IDE_REQ_DATA_XFER    5
#define IDE_REQ_RESET        6

// ATA commands
#define ATA_CMD_RECALIBRATE      0x10
#define ATA_CMD_READ_SECTORS     0x20
#define ATA_CMD_WRITE_SECTORS    0x30
#define ATA_CMD_INIT_DEV_PARAMS  0x91
#define ATA_CMD_SET_MULTIPLE     0xC6
#define ATA_CMD_IDLE_IMMEDIATE   0xE1
#define ATA_CMD_PACKET           0xA0
#define ATA_CMD_IDENTIFY_PKT     0xA1
#define ATA_CMD_IDENTIFY         0xEC
#define ATA_CMD_SET_FEATURES     0xEF

// Status word bit positions for mgmt register 5 writes
#define IDE_ST_ERR           (1u << 8)
#define IDE_ST_LAST_READ     (1u << 9)
#define IDE_ST_IRQ           (1u << 10)
#define IDE_ST_DRQ           (1u << 11)
#define IDE_ST_DSC           (1u << 12)
#define IDE_ST_FAST_READ     (1u << 13)
#define IDE_ST_DRDY          (1u << 14)
#define IDE_ST_BSY           (1u << 15)

#define CORE_CTRL_RESET      (1u << 0)
#define CORE_CTRL_ROM_LOADED (1u << 1)

#define CFG0_VIDEO_ENABLE    (1u << 0)
#define CFG0_AUDIO_ENABLE    (1u << 1)
#define CFG0_BOOT_SHIFT      2
#define CFG0_FLOPPY_SHIFT    4
#define CFG0_EXTRA_SHIFT     6

#define CFG1_LPDDR_ENABLE      (1u << 0)
#define CFG1_LAYOUT_VALID      (1u << 1)
#define CFG1_BIOS_PRESENT      (1u << 2)
#define CFG1_VGABIOS_PRESENT   (1u << 3)
#define CFG1_BOOTBLOB_PRESENT  (1u << 4)

// x86 BIOS ROM lives at physical 0xF0000-0xFFFFF (64K).
// With dedicated FPGA LPDDR4B, addresses map directly (no arena base offset).
#define BIOS_X86_OFFSET      0x000F0000u
#define BIOS_MAX_SIZE        0x00010000u   // 64 KB

// VGA BIOS option ROM lives at physical 0xC0000-0xCFFFF (up to 64K).
// Bochs VGABIOS with VBE is ~40 KB, needs more than the legacy 32 KB window.
#define VGABIOS_X86_OFFSET   0x000C0000u
#define VGABIOS_MAX_SIZE     0x00010000u   // 64 KB

// ---- DDR memory carveout: single source of truth ----
// The CPU's 64 MB physical space is divided into:
//   0x00000000 - 0x0009FFFF : Conventional memory (640 KB)
//   0x000A0000 - 0x000BFFFF : VGA window (128 KB, banked to VRAM in DISPI mode)
//   0x000C0000 - 0x000CFFFF : VGA BIOS (up to 64 KB)
//   0x000F0000 - 0x000FFFFF : System BIOS (64 KB)
//   0x00100000 - SVGA_VRAM_BASE-1 : Extended memory (usable by OS)
//   SVGA_VRAM_BASE - SVGA_VRAM_END : SVGA VRAM (hidden from OS, CPU-writable)
//   CAPTURE_FB_BASE - CAPTURE_FB_END : VGA capture framebuffer (hidden)
//
// The --himem parameter must cover the VRAM region so the CPU can write to it
// via banked DISPI. The CMOS values must NOT include VRAM so the OS doesn't
// allocate into it. All reporting paths must derive from these constants.
#define SVGA_VRAM_BASE       0x03700000u
#define SVGA_VRAM_SIZE       0x00800000u   // 8 MB (128 x 64K banks)
#define CAPTURE_FB_BASE_ADDR 0x03F00000u
#define CAPTURE_FB_SIZE_TOTAL 0x00200000u  // 2 MB (2 x 1 MB double-buffered)
#define USABLE_EXT_MEM_END   SVGA_VRAM_BASE  // extended memory ends here

struct region_value {
    uint32_t offset;
    uint32_t size;
};

typedef struct {
    uint8_t code;
    uint8_t extended;
} ps2_map_t;

#define MAX_KEYBOARD_DEVS 8
#define MAX_KEYBOARD_INFO 128
#define PS2_KBD_FIFO_FULL (1u << 0)

static ps2_map_t g_ps2_keymap[256];
static int g_keyboard_fds[MAX_KEYBOARD_DEVS];
static int g_keyboard_grabbed[MAX_KEYBOARD_DEVS];
static int g_keyboard_has_leds[MAX_KEYBOARD_DEVS];
static char g_keyboard_group[MAX_KEYBOARD_DEVS][MAX_KEYBOARD_INFO];
static char g_keyboard_name[MAX_KEYBOARD_DEVS][MAX_KEYBOARD_INFO];
static int g_keyboard_count;
static int g_keyboard_ready;

static void init_ps2_keymap(void)
{
    memset(g_ps2_keymap, 0xFF, sizeof(g_ps2_keymap));

    g_ps2_keymap[KEY_A] = (ps2_map_t){0x1C, 0};
    g_ps2_keymap[KEY_B] = (ps2_map_t){0x32, 0};
    g_ps2_keymap[KEY_C] = (ps2_map_t){0x21, 0};
    g_ps2_keymap[KEY_D] = (ps2_map_t){0x23, 0};
    g_ps2_keymap[KEY_E] = (ps2_map_t){0x24, 0};
    g_ps2_keymap[KEY_F] = (ps2_map_t){0x2B, 0};
    g_ps2_keymap[KEY_G] = (ps2_map_t){0x34, 0};
    g_ps2_keymap[KEY_H] = (ps2_map_t){0x33, 0};
    g_ps2_keymap[KEY_I] = (ps2_map_t){0x43, 0};
    g_ps2_keymap[KEY_J] = (ps2_map_t){0x3B, 0};
    g_ps2_keymap[KEY_K] = (ps2_map_t){0x42, 0};
    g_ps2_keymap[KEY_L] = (ps2_map_t){0x4B, 0};
    g_ps2_keymap[KEY_M] = (ps2_map_t){0x3A, 0};
    g_ps2_keymap[KEY_N] = (ps2_map_t){0x31, 0};
    g_ps2_keymap[KEY_O] = (ps2_map_t){0x44, 0};
    g_ps2_keymap[KEY_P] = (ps2_map_t){0x4D, 0};
    g_ps2_keymap[KEY_Q] = (ps2_map_t){0x15, 0};
    g_ps2_keymap[KEY_R] = (ps2_map_t){0x2D, 0};
    g_ps2_keymap[KEY_S] = (ps2_map_t){0x1B, 0};
    g_ps2_keymap[KEY_T] = (ps2_map_t){0x2C, 0};
    g_ps2_keymap[KEY_U] = (ps2_map_t){0x3C, 0};
    g_ps2_keymap[KEY_V] = (ps2_map_t){0x2A, 0};
    g_ps2_keymap[KEY_W] = (ps2_map_t){0x1D, 0};
    g_ps2_keymap[KEY_X] = (ps2_map_t){0x22, 0};
    g_ps2_keymap[KEY_Y] = (ps2_map_t){0x35, 0};
    g_ps2_keymap[KEY_Z] = (ps2_map_t){0x1A, 0};

    g_ps2_keymap[KEY_1] = (ps2_map_t){0x16, 0};
    g_ps2_keymap[KEY_2] = (ps2_map_t){0x1E, 0};
    g_ps2_keymap[KEY_3] = (ps2_map_t){0x26, 0};
    g_ps2_keymap[KEY_4] = (ps2_map_t){0x25, 0};
    g_ps2_keymap[KEY_5] = (ps2_map_t){0x2E, 0};
    g_ps2_keymap[KEY_6] = (ps2_map_t){0x36, 0};
    g_ps2_keymap[KEY_7] = (ps2_map_t){0x3D, 0};
    g_ps2_keymap[KEY_8] = (ps2_map_t){0x3E, 0};
    g_ps2_keymap[KEY_9] = (ps2_map_t){0x46, 0};
    g_ps2_keymap[KEY_0] = (ps2_map_t){0x45, 0};

    g_ps2_keymap[KEY_MINUS] = (ps2_map_t){0x4E, 0};
    g_ps2_keymap[KEY_EQUAL] = (ps2_map_t){0x55, 0};
    g_ps2_keymap[KEY_LEFTBRACE] = (ps2_map_t){0x54, 0};
    g_ps2_keymap[KEY_RIGHTBRACE] = (ps2_map_t){0x5B, 0};
    g_ps2_keymap[KEY_SEMICOLON] = (ps2_map_t){0x4C, 0};
    g_ps2_keymap[KEY_APOSTROPHE] = (ps2_map_t){0x52, 0};
    g_ps2_keymap[KEY_GRAVE] = (ps2_map_t){0x0E, 0};
    g_ps2_keymap[KEY_BACKSLASH] = (ps2_map_t){0x5D, 0};
    g_ps2_keymap[KEY_COMMA] = (ps2_map_t){0x41, 0};
    g_ps2_keymap[KEY_DOT] = (ps2_map_t){0x49, 0};
    g_ps2_keymap[KEY_SLASH] = (ps2_map_t){0x4A, 0};

    g_ps2_keymap[KEY_ENTER] = (ps2_map_t){0x5A, 0};
    g_ps2_keymap[KEY_SPACE] = (ps2_map_t){0x29, 0};
    g_ps2_keymap[KEY_BACKSPACE] = (ps2_map_t){0x66, 0};
    g_ps2_keymap[KEY_TAB] = (ps2_map_t){0x0D, 0};
    g_ps2_keymap[KEY_ESC] = (ps2_map_t){0x76, 0};
    g_ps2_keymap[KEY_CAPSLOCK] = (ps2_map_t){0x58, 0};

    g_ps2_keymap[KEY_LEFTSHIFT] = (ps2_map_t){0x12, 0};
    g_ps2_keymap[KEY_RIGHTSHIFT] = (ps2_map_t){0x59, 0};
    g_ps2_keymap[KEY_LEFTCTRL] = (ps2_map_t){0x14, 0};
    g_ps2_keymap[KEY_RIGHTCTRL] = (ps2_map_t){0x14, 1};
    g_ps2_keymap[KEY_LEFTALT] = (ps2_map_t){0x11, 0};
    g_ps2_keymap[KEY_RIGHTALT] = (ps2_map_t){0x11, 1};

    g_ps2_keymap[KEY_F1] = (ps2_map_t){0x05, 0};
    g_ps2_keymap[KEY_F2] = (ps2_map_t){0x06, 0};
    g_ps2_keymap[KEY_F3] = (ps2_map_t){0x04, 0};
    g_ps2_keymap[KEY_F4] = (ps2_map_t){0x0C, 0};
    g_ps2_keymap[KEY_F5] = (ps2_map_t){0x03, 0};
    g_ps2_keymap[KEY_F6] = (ps2_map_t){0x0B, 0};
    g_ps2_keymap[KEY_F7] = (ps2_map_t){0x83, 0};
    g_ps2_keymap[KEY_F8] = (ps2_map_t){0x0A, 0};
    g_ps2_keymap[KEY_F9] = (ps2_map_t){0x01, 0};
    g_ps2_keymap[KEY_F10] = (ps2_map_t){0x09, 0};
    g_ps2_keymap[KEY_F11] = (ps2_map_t){0x78, 0};
    g_ps2_keymap[KEY_F12] = (ps2_map_t){0x07, 0};

    g_ps2_keymap[KEY_UP] = (ps2_map_t){0x75, 1};
    g_ps2_keymap[KEY_DOWN] = (ps2_map_t){0x72, 1};
    g_ps2_keymap[KEY_LEFT] = (ps2_map_t){0x6B, 1};
    g_ps2_keymap[KEY_RIGHT] = (ps2_map_t){0x74, 1};
    g_ps2_keymap[KEY_HOME] = (ps2_map_t){0x6C, 1};
    g_ps2_keymap[KEY_END] = (ps2_map_t){0x69, 1};
    g_ps2_keymap[KEY_PAGEUP] = (ps2_map_t){0x7D, 1};
    g_ps2_keymap[KEY_PAGEDOWN] = (ps2_map_t){0x7A, 1};
    g_ps2_keymap[KEY_INSERT] = (ps2_map_t){0x70, 1};
    g_ps2_keymap[KEY_DELETE] = (ps2_map_t){0x71, 1};

    g_ps2_keymap[KEY_KPENTER] = (ps2_map_t){0x5A, 1};
    g_ps2_keymap[KEY_KPSLASH] = (ps2_map_t){0x4A, 1};
    g_ps2_keymap[KEY_KPASTERISK] = (ps2_map_t){0x7C, 0};
    g_ps2_keymap[KEY_KPMINUS] = (ps2_map_t){0x7B, 0};
    g_ps2_keymap[KEY_KPPLUS] = (ps2_map_t){0x79, 0};
    g_ps2_keymap[KEY_KP0] = (ps2_map_t){0x70, 0};
    g_ps2_keymap[KEY_KP1] = (ps2_map_t){0x69, 0};
    g_ps2_keymap[KEY_KP2] = (ps2_map_t){0x72, 0};
    g_ps2_keymap[KEY_KP3] = (ps2_map_t){0x7A, 0};
    g_ps2_keymap[KEY_KP4] = (ps2_map_t){0x6B, 0};
    g_ps2_keymap[KEY_KP5] = (ps2_map_t){0x73, 0};
    g_ps2_keymap[KEY_KP6] = (ps2_map_t){0x74, 0};
    g_ps2_keymap[KEY_KP7] = (ps2_map_t){0x6C, 0};
    g_ps2_keymap[KEY_KP8] = (ps2_map_t){0x75, 0};
    g_ps2_keymap[KEY_KP9] = (ps2_map_t){0x7D, 0};
    g_ps2_keymap[KEY_KPDOT] = (ps2_map_t){0x71, 0};
}

static int is_keyboard_fd(int fd)
{
    unsigned long evbits[2] = {0, 0};
    unsigned long keybits[(KEY_MAX / (8 * sizeof(unsigned long))) + 1];

    memset(keybits, 0, sizeof(keybits));
    if (ioctl(fd, EVIOCGBIT(0, sizeof(evbits)), evbits) < 0)
        return 0;
    if ((evbits[0] & (1UL << EV_KEY)) == 0)
        return 0;
    if (ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(keybits)), keybits) < 0)
        return 0;

    return (keybits[KEY_A / (8 * sizeof(unsigned long))] >>
            (KEY_A % (8 * sizeof(unsigned long)))) & 1UL;
}

static void trim_keyboard_group(char *group)
{
    char *slash;
    char *tail;

    slash = strrchr(group, '/');
    if (!slash)
        return;

    tail = slash + 1;
    if (strncmp(tail, "input", 5) != 0)
        return;

    tail += 5;
    if (*tail == '\0')
        return;

    while (*tail != '\0') {
        if (*tail < '0' || *tail > '9')
            return;
        tail++;
    }

    *slash = '\0';
}

static int keyboard_is_consumer_device(const char *name)
{
    if (strstr(name, "Consumer Control") != NULL)
        return 1;
    if (strstr(name, "System Control") != NULL)
        return 1;
    return 0;
}

static int keyboard_get_info(int fd, char *name, size_t name_len,
                             char *group, size_t group_len, int *has_leds)
{
    unsigned long ledbits[(LED_MAX / (8 * sizeof(unsigned long))) + 1];
    char phys[MAX_KEYBOARD_INFO];

    memset(phys, 0, sizeof(phys));
    memset(ledbits, 0, sizeof(ledbits));

    if (ioctl(fd, EVIOCGNAME(name_len), name) < 0) {
        snprintf(name, name_len, "unknown");
    } else {
        name[name_len - 1] = '\0';
    }

    if (ioctl(fd, EVIOCGPHYS(sizeof(phys)), phys) < 0 || phys[0] == '\0') {
        snprintf(group, group_len, "%s", name);
    } else {
        snprintf(group, group_len, "%s", phys);
        trim_keyboard_group(group);
    }

    if (ioctl(fd, EVIOCGBIT(EV_LED, sizeof(ledbits)), ledbits) < 0) {
        *has_leds = 0;
    } else {
        size_t i;
        *has_leds = 0;
        for (i = 0; i < sizeof(ledbits) / sizeof(ledbits[0]); i++) {
            if (ledbits[i] != 0) {
                *has_leds = 1;
                break;
            }
        }
    }

    return 0;
}

static void keyboard_close_devices(void)
{
    int i;

    for (i = 0; i < g_keyboard_count; i++) {
        if (g_keyboard_fds[i] >= 0 && g_keyboard_grabbed[i])
            (void)ioctl(g_keyboard_fds[i], EVIOCGRAB, 0);
        if (g_keyboard_fds[i] >= 0)
            close(g_keyboard_fds[i]);
        g_keyboard_fds[i] = -1;
        g_keyboard_grabbed[i] = 0;
        g_keyboard_has_leds[i] = 0;
        g_keyboard_group[i][0] = '\0';
        g_keyboard_name[i][0] = '\0';
    }
    g_keyboard_count = 0;
    g_keyboard_ready = 0;
}

static void keyboard_select_primary(void)
{
    int best = -1;
    int best_score = -1;

    for (int i = 0; i < g_keyboard_count; i++) {
        int score = 0;

        if (g_keyboard_grabbed[i])
            score += 4;
        if (g_keyboard_has_leds[i])
            score += 2;
        if (best < 0 || score > best_score) {
            best = i;
            best_score = score;
        }
    }

    if (g_keyboard_count <= 1 || best < 0)
        return;

    // keeping primary, closing others

    for (int i = 0; i < g_keyboard_count; i++) {
        if (i == best)
            continue;
        if (g_keyboard_fds[i] >= 0 && g_keyboard_grabbed[i])
            (void)ioctl(g_keyboard_fds[i], EVIOCGRAB, 0);
        if (g_keyboard_fds[i] >= 0)
            close(g_keyboard_fds[i]);
        g_keyboard_fds[i] = -1;
        g_keyboard_grabbed[i] = 0;
        g_keyboard_has_leds[i] = 0;
        g_keyboard_group[i][0] = '\0';
        g_keyboard_name[i][0] = '\0';
    }

    if (best != 0) {
        g_keyboard_fds[0] = g_keyboard_fds[best];
        g_keyboard_grabbed[0] = g_keyboard_grabbed[best];
        g_keyboard_has_leds[0] = g_keyboard_has_leds[best];
        snprintf(g_keyboard_group[0], sizeof(g_keyboard_group[0]), "%s",
                 g_keyboard_group[best]);
        snprintf(g_keyboard_name[0], sizeof(g_keyboard_name[0]), "%s",
                 g_keyboard_name[best]);

        g_keyboard_fds[best] = -1;
        g_keyboard_grabbed[best] = 0;
        g_keyboard_has_leds[best] = 0;
        g_keyboard_group[best][0] = '\0';
        g_keyboard_name[best][0] = '\0';
    }

    g_keyboard_count = 1;
}

static void keyboard_open_devices(void)
{
    DIR *dir;
    struct dirent *ent;

    keyboard_close_devices();
    init_ps2_keymap();

    dir = opendir("/dev/input");
    if (!dir) {
        fprintf(stderr, "KBD: unable to open /dev/input: %s\n", strerror(errno));
        return;
    }

    while ((ent = readdir(dir)) != NULL) {
        char path[512];
        char group[MAX_KEYBOARD_INFO];
        char name[MAX_KEYBOARD_INFO];
        int has_leds;
        int slot;
        int fd;

        if (strncmp(ent->d_name, "event", 5) != 0)
            continue;

        snprintf(path, sizeof(path), "/dev/input/%s", ent->d_name);
        fd = open(path, O_RDONLY | O_NONBLOCK);
        if (fd < 0)
            continue;

        if (!is_keyboard_fd(fd)) {
            close(fd);
            continue;
        }

        keyboard_get_info(fd, name, sizeof(name), group, sizeof(group), &has_leds);

        if (keyboard_is_consumer_device(name)) {
            close(fd);
            continue;
        }

        slot = -1;
        for (int i = 0; i < g_keyboard_count; i++) {
            if (strcmp(g_keyboard_group[i], group) == 0) {
                slot = i;
                break;
            }
        }

        if (slot >= 0) {
            if (has_leds && !g_keyboard_has_leds[slot]) {
                if (g_keyboard_fds[slot] >= 0 && g_keyboard_grabbed[slot])
                    (void)ioctl(g_keyboard_fds[slot], EVIOCGRAB, 0);
                close(g_keyboard_fds[slot]);

                if (ioctl(fd, EVIOCGRAB, 1) == 0) {
                    g_keyboard_grabbed[slot] = 1;
                } else {
                    g_keyboard_grabbed[slot] = 0;
                    fprintf(stderr, "KBD: warning: EVIOCGRAB failed for %s: %s\n",
                            path, strerror(errno));
                }

                g_keyboard_fds[slot] = fd;
                g_keyboard_has_leds[slot] = has_leds;
                snprintf(g_keyboard_name[slot], sizeof(g_keyboard_name[slot]), "%s", name);
            } else {
                close(fd);
            }
            continue;
        }

        if (g_keyboard_count >= MAX_KEYBOARD_DEVS) {
            close(fd);
            break;
        }

        if (ioctl(fd, EVIOCGRAB, 1) == 0) {
            g_keyboard_grabbed[g_keyboard_count] = 1;
        } else {
            g_keyboard_grabbed[g_keyboard_count] = 0;
            fprintf(stderr, "KBD: warning: EVIOCGRAB failed for %s: %s\n",
                    path, strerror(errno));
        }

        g_keyboard_fds[g_keyboard_count] = fd;
        snprintf(g_keyboard_group[g_keyboard_count], sizeof(g_keyboard_group[g_keyboard_count]),
                 "%s", group);
        snprintf(g_keyboard_name[g_keyboard_count], sizeof(g_keyboard_name[g_keyboard_count]),
                 "%s", name);
        g_keyboard_has_leds[g_keyboard_count] = has_leds;
        g_keyboard_count++;
    }

    closedir(dir);
    keyboard_select_primary();
    g_keyboard_ready = 1;
    if (g_keyboard_count > 0)
        printf("KBD: %s\n", g_keyboard_name[0]);
}

static int keyboard_write_byte(volatile uint8_t *base, uint8_t byte)
{
    volatile uint32_t *kbd_data_reg = (volatile uint32_t *)(base + KBD_DATA_OFF);
    volatile uint32_t *kbd_status_reg = (volatile uint32_t *)(base + KBD_STATUS_OFF);
    int spins = 2000;

    while (((*kbd_status_reg) & PS2_KBD_FIFO_FULL) != 0 && spins-- > 0)
        usleep(100);

    if (((*kbd_status_reg) & PS2_KBD_FIFO_FULL) != 0)
        return -1;

    *kbd_data_reg = byte;
    return 0;
}

static void keyboard_send_event(volatile uint8_t *base, uint16_t key_code, int pressed)
{
    ps2_map_t map;

    if (key_code >= 256)
        return;

    map = g_ps2_keymap[key_code];
    if (map.code == 0xFF)
        return;

    if (map.extended && keyboard_write_byte(base, 0xE0) != 0)
        return;
    if (!pressed && keyboard_write_byte(base, 0xF0) != 0)
        return;
    (void)keyboard_write_byte(base, map.code);
}

// F12 = OSD toggle hotkey (not passed through to PS/2)
#define OSD_HOTKEY  KEY_F12

// Forward declaration — defined in gamepad section below
static uint32_t g_joy0_raw;

static void keyboard_pump_events(volatile uint8_t *base)
{
    int i;

    if (!g_keyboard_ready)
        keyboard_open_devices();

    volatile uint32_t *raw_reg = (volatile uint32_t *)(base + INPUT_P1_RAW_OFF);

    for (i = 0; i < g_keyboard_count; i++) {
        struct input_event ev;
        ssize_t got;

        do {
            got = read(g_keyboard_fds[i], &ev, sizeof(ev));
            if (got == (ssize_t)sizeof(ev) && ev.type == EV_KEY) {
                // F12 toggles OSD — do NOT pass to PS/2
                if (ev.code == OSD_HOTKEY) {
                    if (ev.value == 1) {
                        g_joy0_raw |= JOY_OSD;
                        *raw_reg = g_joy0_raw;
                    } else if (ev.value == 0) {
                        g_joy0_raw &= ~JOY_OSD;
                        *raw_reg = g_joy0_raw;
                    }
                    continue;
                }

                // When OSD is open, map keyboard to joy bits for navigation
                uint32_t osd_st = *(volatile uint32_t *)(base + OSD_STATUS_OFF);
                if (osd_st & 1) {
                    int joy_bit = -1;
                    switch (ev.code) {
                        case KEY_UP:    joy_bit = 3; break;  // JOY_UP
                        case KEY_DOWN:  joy_bit = 2; break;  // JOY_DOWN
                        case KEY_LEFT:  joy_bit = 1; break;  // JOY_LEFT
                        case KEY_RIGHT: joy_bit = 0; break;  // JOY_RIGHT
                        case KEY_ENTER: joy_bit = 9; break;  // JOY_A (action)
                        case KEY_ESC:   joy_bit = 7; break;  // JOY_B (back)
                    }
                    if (joy_bit >= 0) {
                        if (ev.value)
                            g_joy0_raw |= (1u << joy_bit);
                        else
                            g_joy0_raw &= ~(1u << joy_bit);
                        *raw_reg = g_joy0_raw;
                        continue;
                    }
                    continue;  // swallow all other keys while OSD is open
                }

                if (ev.value == 1 || ev.value == 2)
                    keyboard_send_event(base, ev.code, 1);
                else if (ev.value == 0)
                    keyboard_send_event(base, ev.code, 0);
            }
        } while (got == (ssize_t)sizeof(ev));
    }
}

// ---------------------------------------------------------------
// Gamepad input (evdev → bridge INPUT_P1_RAW for OSD FSM)
// ---------------------------------------------------------------
static int g_gamepad_fd = -1;
// g_joy0_raw declared above keyboard_pump_events (shared with keyboard OSD hotkey)

static int evdev_btn_to_joy_bit(int code)
{
    switch (code) {
        case BTN_DPAD_RIGHT: return 0;
        case BTN_DPAD_LEFT:  return 1;
        case BTN_DPAD_DOWN:  return 2;
        case BTN_DPAD_UP:    return 3;
        case BTN_START:      return 4;
        case BTN_SELECT:     return 5;
        case BTN_C:          return 5;
        case KEY_BACK:       return 5;
        case BTN_Z:          return 4;
        case KEY_SEARCH:     return 16;
        case BTN_MODE:       return 16;
        case BTN_WEST:       return 6;
        case BTN_SOUTH:      return 9;
        case BTN_NORTH:      return 8;
        case BTN_EAST:       return 7;
        case BTN_TL:         return 10;
        case BTN_TR:         return 11;
        case BTN_TL2:        return 12;
        case BTN_TR2:        return 13;
        case BTN_THUMBL:     return 14;
        case BTN_THUMBR:     return 15;
        default:             return -1;
    }
}

static void gamepad_open(void)
{
    if (g_gamepad_fd >= 0) return;

    for (int i = 0; i < 32; i++) {
        char path[32];
        snprintf(path, sizeof(path), "/dev/input/event%d", i);
        int fd = open(path, O_RDONLY | O_NONBLOCK);
        if (fd < 0) continue;

        unsigned long keybits[(KEY_MAX / (8 * sizeof(unsigned long))) + 1];
        unsigned long absbits[(ABS_MAX / (8 * sizeof(unsigned long))) + 1];
        memset(keybits, 0, sizeof(keybits));
        memset(absbits, 0, sizeof(absbits));
        ioctl(fd, EVIOCGBIT(EV_KEY, sizeof(keybits)), keybits);
        ioctl(fd, EVIOCGBIT(EV_ABS, sizeof(absbits)), absbits);

        int is_gamepad =
            (keybits[BTN_GAMEPAD / (8 * sizeof(unsigned long))] >>
             (BTN_GAMEPAD % (8 * sizeof(unsigned long)))) & 1UL;
        if (!is_gamepad)
            is_gamepad = (keybits[BTN_SOUTH / (8 * sizeof(unsigned long))] >>
                          (BTN_SOUTH % (8 * sizeof(unsigned long)))) & 1UL;

        if (is_gamepad) {
            char name[256] = "Unknown";
            ioctl(fd, EVIOCGNAME(sizeof(name)), name);
            printf("OSD: gamepad found: %s (%s)\n", name, path);
            g_gamepad_fd = fd;
            g_joy0_raw = 0;
            return;
        }
        close(fd);
    }
}

static void gamepad_close(void)
{
    if (g_gamepad_fd >= 0) {
        close(g_gamepad_fd);
        g_gamepad_fd = -1;
    }
    g_joy0_raw = 0;
}

static void gamepad_pump(volatile uint8_t *base)
{
    if (g_gamepad_fd < 0) return;

    volatile uint32_t *raw_reg = (volatile uint32_t *)(base + INPUT_P1_RAW_OFF);
    struct input_event ev;
    ssize_t got;
    int changed = 0;

    do {
        got = read(g_gamepad_fd, &ev, sizeof(ev));
        if (got != (ssize_t)sizeof(ev)) break;

        if (ev.type == EV_KEY) {
            int bit = evdev_btn_to_joy_bit(ev.code);
            if (bit >= 0) {
                if (ev.value)
                    g_joy0_raw |= (1u << bit);
                else
                    g_joy0_raw &= ~(1u << bit);
                changed = 1;
            }
        } else if (ev.type == EV_ABS) {
            // D-pad via hat axes
            if (ev.code == ABS_HAT0X) {
                g_joy0_raw &= ~(JOY_LEFT | JOY_RIGHT);
                if (ev.value < 0) g_joy0_raw |= JOY_LEFT;
                else if (ev.value > 0) g_joy0_raw |= JOY_RIGHT;
                changed = 1;
            } else if (ev.code == ABS_HAT0Y) {
                g_joy0_raw &= ~(JOY_UP | JOY_DOWN);
                if (ev.value < 0) g_joy0_raw |= JOY_UP;
                else if (ev.value > 0) g_joy0_raw |= JOY_DOWN;
                changed = 1;
            }
        }
    } while (1);

    if (changed)
        *raw_reg = g_joy0_raw;
}

static int load_file_to_lpddr4b(volatile uint8_t *bridge_base,
                                uint32_t target_addr, const char *filepath,
                                uint32_t max_size, uint32_t *out_size)
{
    volatile uint32_t *loader_addr   = (volatile uint32_t *)(bridge_base + LOADER_ADDR_OFF);
    volatile uint32_t *loader_data   = (volatile uint32_t *)(bridge_base + LOADER_DATA_OFF);
    volatile uint32_t *loader_status = (volatile uint32_t *)(bridge_base + LOADER_STATUS_OFF);

    FILE *fp = fopen(filepath, "rb");
    if (!fp) {
        fprintf(stderr, "Cannot open '%s': %s\n", filepath, strerror(errno));
        return -1;
    }

    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    fseek(fp, 0, SEEK_SET);

    if (fsize <= 0) {
        fprintf(stderr, "File '%s' is empty\n", filepath);
        fclose(fp);
        return -1;
    }
    if ((uint32_t)fsize > max_size) {
        fprintf(stderr, "File '%s' is %ld bytes, max %u\n", filepath, fsize, max_size);
        fclose(fp);
        return -1;
    }

    // Read entire file into buffer
    // Pad to 4-byte alignment for 32-bit writes
    size_t padded = ((size_t)fsize + 3) & ~3u;
    uint8_t *buf = calloc(1, padded);
    if (!buf) {
        fprintf(stderr, "malloc(%zu) failed\n", padded);
        fclose(fp);
        return -1;
    }

    if (fread(buf, 1, (size_t)fsize, fp) != (size_t)fsize) {
        fprintf(stderr, "Failed to read '%s'\n", filepath);
        free(buf);
        fclose(fp);
        return -1;
    }
    fclose(fp);

    // Wait for EMIF calibration to complete (bit 1 of LOADER_STATUS)
    printf("Waiting for EMIF calibration...\n");
    int cal_timeout = 5000;  // 5 seconds at 1ms intervals
    while (!(*loader_status & 2) && --cal_timeout > 0)
        usleep(1000);
    if (cal_timeout == 0) {
        fprintf(stderr, "EMIF calibration timeout (LOADER_STATUS=0x%08X)\n",
                *loader_status);
        free(buf);
        return -1;
    }
    uint32_t ls = *loader_status;
    printf("EMIF calibrated (LOADER_STATUS=0x%08X cal=%u pending=%u test_passed=%u state=%u)\n",
           ls, (ls >> 1) & 1, ls & 1, (ls >> 7) & 1, (ls >> 4) & 7);

    // Set starting address in LPDDR4B
    *loader_addr = target_addr;

    // Write 32-bit words through the loader data register
    // Each write auto-increments the address by 4
    uint32_t *words = (uint32_t *)buf;
    size_t nwords = padded / 4;
    int timeout_count;

    for (size_t i = 0; i < nwords; i++) {
        // Wait for loader not busy (should be fast at ~310 MHz EMIF clock)
        timeout_count = 100000;
        while ((*loader_status & 1) && --timeout_count > 0)
            ;
        if (timeout_count == 0) {
            uint32_t st = *loader_status;
            fprintf(stderr, "Loader busy timeout at word %zu / %zu (STATUS=0x%08X state=%u test=%u)\n",
                    i, nwords, st, (st >> 4) & 7, (st >> 7) & 1);
            free(buf);
            return -1;
        }

        *loader_data = words[i];
    }

    // Wait for final write to complete
    timeout_count = 1000;
    while ((*loader_status & 1) && --timeout_count > 0)
        ;

    free(buf);

    *out_size = (uint32_t)fsize;
    printf("Loaded '%s' (%u bytes) to LPDDR4B at 0x%08X via register loader\n",
           filepath, (uint32_t)fsize, target_addr);
    return 0;
}

static uint32_t read_lpddr4b_word(volatile uint8_t *bridge_base, uint32_t addr)
{
    volatile uint32_t *loader_addr   = (volatile uint32_t *)(bridge_base + LOADER_ADDR_OFF);
    volatile uint32_t *loader_status = (volatile uint32_t *)(bridge_base + LOADER_STATUS_OFF);
    volatile uint32_t *rd_trigger    = (volatile uint32_t *)(bridge_base + LOADER_RD_TRIG_OFF);
    volatile uint32_t *rd_data       = (volatile uint32_t *)(bridge_base + LOADER_RD_DATA_OFF);

    // Set address
    *loader_addr = addr;

    // Trigger read
    *rd_trigger = 1;

    // Wait for rd_pending (bit 2) to clear
    int timeout = 100000;
    while ((*loader_status & 4) && --timeout > 0)
        ;
    if (timeout == 0) {
        fprintf(stderr, "Read timeout at 0x%08X (STATUS=0x%08X)\n",
                addr, *loader_status);
        return 0xDEADDEAD;
    }

    return *rd_data;
}

static void verify_lpddr4b(volatile uint8_t *bridge_base, uint32_t base_addr,
                            const char *filepath, uint32_t max_words)
{
    FILE *fp = fopen(filepath, "rb");
    if (!fp) {
        fprintf(stderr, "Cannot open '%s' for verify: %s\n", filepath, strerror(errno));
        return;
    }

    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    fseek(fp, 0, SEEK_SET);

    size_t padded = ((size_t)fsize + 3) & ~3u;
    uint8_t *buf = calloc(1, padded);
    if (!buf) { fclose(fp); return; }
    fread(buf, 1, (size_t)fsize, fp);
    fclose(fp);

    uint32_t *words = (uint32_t *)buf;
    size_t nwords = padded / 4;
    if (max_words > 0 && nwords > max_words)
        nwords = max_words;

    uint32_t errors = 0;
    printf("Verifying %zu words at 0x%08X...\n", nwords, base_addr);

    for (size_t i = 0; i < nwords; i++) {
        uint32_t addr = base_addr + (uint32_t)(i * 4);
        uint32_t got = read_lpddr4b_word(bridge_base, addr);
        if (got != words[i]) {
            printf("  MISMATCH [0x%08X]: expected 0x%08X got 0x%08X\n",
                   addr, words[i], got);
            errors++;
            if (errors >= 16) {
                printf("  ... stopping after 16 mismatches\n");
                break;
            }
        }
    }

    if (errors == 0)
        printf("Verify OK: all %zu words match.\n", nwords);
    else
        printf("Verify FAILED: %u mismatches.\n", errors);

    free(buf);
}

static void dump_lpddr4b_words(volatile uint8_t *bridge_base, uint32_t base_addr,
                               uint32_t count)
{
    printf("LPDDR dump at 0x%08X (%u words)\n", base_addr, count);
    for (uint32_t i = 0; i < count; i++) {
        if ((i & 3u) == 0)
            printf("  %08X:", base_addr + (i * 4));

        printf(" %08X", read_lpddr4b_word(bridge_base, base_addr + (i * 4)));

        if ((i & 3u) == 3u || i + 1 == count)
            printf("\n");
    }
}

// ---- Framebuffer diagnostic readback ----
// FB_BASE = 0x03F00000, line stride = 1600 bytes (800 px * 2 bytes/px)
// Pixel format: RGB565 (16-bit, little-endian in each 32-bit word)
#define FB_BASE_ADDR   0x03F00000u
#define FB_LINE_BYTES  1600u

static void dump_fb_rect(volatile uint8_t *bridge_base,
                         uint32_t x, uint32_t y, uint32_t w, uint32_t h)
{
    printf("Framebuffer dump (%u,%u) %ux%u  [FB_BASE=0x%08X, stride=%u]\n",
           x, y, w, h, FB_BASE_ADDR, FB_LINE_BYTES);
    printf("Format: RGB565 (RRRRRGGG_GGGBBBBB) → [R G B]\n\n");

    for (uint32_t row = 0; row < h; row++) {
        uint32_t py = y + row;
        printf("  Y=%3u: ", py);

        for (uint32_t col = 0; col < w; col++) {
            uint32_t px = x + col;
            // Each pixel is 2 bytes.  Read 32-bit word containing this pixel.
            uint32_t byte_addr = FB_BASE_ADDR + py * FB_LINE_BYTES + (px & ~1u) * 2;
            uint32_t word = read_lpddr4b_word(bridge_base, byte_addr);

            // Extract the correct 16-bit half
            uint16_t rgb565 = (px & 1) ? (uint16_t)(word >> 16) : (uint16_t)(word & 0xFFFF);

            // Decode RGB565 → 8-bit channels
            uint8_t r = (rgb565 >> 11) & 0x1F;
            uint8_t g = (rgb565 >>  5) & 0x3F;
            uint8_t b = (rgb565 >>  0) & 0x1F;

            if (col > 0) printf(" ");
            printf("%04X[%2u %2u %2u]", rgb565, r, g, b);
        }
        printf("\n");
    }
}

static void save_fb_ppm(volatile uint8_t *bridge_base,
                        uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        const char *filepath)
{
    // Scale up 4x for visibility (nearest-neighbor)
    uint32_t scale = 4;
    uint32_t out_w = w * scale;
    uint32_t out_h = h * scale;

    FILE *fp = fopen(filepath, "wb");
    if (!fp) {
        fprintf(stderr, "Cannot open %s: %s\n", filepath, strerror(errno));
        return;
    }

    fprintf(fp, "P6\n%u %u\n255\n", out_w, out_h);

    // Read one source row at a time, write scaled rows
    uint8_t *row_rgb = (uint8_t *)malloc(w * 3);
    if (!row_rgb) { fclose(fp); return; }

    for (uint32_t row = 0; row < h; row++) {
        uint32_t py = y + row;

        // Read source pixels for this row
        for (uint32_t col = 0; col < w; col++) {
            uint32_t px = x + col;
            uint32_t byte_addr = FB_BASE_ADDR + py * FB_LINE_BYTES + (px & ~1u) * 2;
            uint32_t word = read_lpddr4b_word(bridge_base, byte_addr);
            uint16_t rgb565 = (px & 1) ? (uint16_t)(word >> 16) : (uint16_t)(word & 0xFFFF);

            // RGB565 → RGB888 (same expansion as FPGA: replicate MSBs into LSBs)
            uint8_t r5 = (rgb565 >> 11) & 0x1F;
            uint8_t g6 = (rgb565 >>  5) & 0x3F;
            uint8_t b5 = (rgb565 >>  0) & 0x1F;
            row_rgb[col*3 + 0] = (r5 << 3) | (r5 >> 2);
            row_rgb[col*3 + 1] = (g6 << 2) | (g6 >> 4);
            row_rgb[col*3 + 2] = (b5 << 3) | (b5 >> 2);
        }

        // Write this row 'scale' times, each pixel repeated 'scale' times
        for (uint32_t sy = 0; sy < scale; sy++) {
            for (uint32_t col = 0; col < w; col++) {
                for (uint32_t sx = 0; sx < scale; sx++) {
                    fwrite(&row_rgb[col*3], 1, 3, fp);
                }
            }
        }
    }

    free(row_rgb);
    fclose(fp);
    printf("Saved %ux%u PPM (%ux%u source, %ux scaled) to %s\n",
           out_w, out_h, w, h, scale, filepath);
}

// Forward declaration (used in combined_service_loop and main status print)
static const char *boot_dev_name(unsigned v);

// ---- IDE management helpers ----

static void mgmt_write_reg(volatile uint8_t *bridge_base,
                            uint16_t addr, uint16_t data)
{
    volatile uint32_t *mgmt_addr   = (volatile uint32_t *)(bridge_base + MGMT_ADDR_OFF);
    volatile uint32_t *mgmt_wdata  = (volatile uint32_t *)(bridge_base + MGMT_WDATA_TRIG_OFF);
    volatile uint32_t *mgmt_status = (volatile uint32_t *)(bridge_base + MGMT_STATUS_OFF);

    // Wait for any pending write to complete
    int timeout = 100000;
    while ((*mgmt_status & 1) && --timeout > 0)
        ;
    if (timeout == 0) {
        fprintf(stderr, "mgmt_write_reg: wr_pending timeout (STATUS=0x%08X)\n",
                *mgmt_status);
        return;
    }

    *mgmt_addr = addr;
    *mgmt_wdata = data;  // triggers CDC write pulse
}

static uint16_t mgmt_read_reg(volatile uint8_t *bridge_base, uint16_t addr)
{
    volatile uint32_t *mgmt_addr   = (volatile uint32_t *)(bridge_base + MGMT_ADDR_OFF);
    volatile uint32_t *mgmt_rd     = (volatile uint32_t *)(bridge_base + MGMT_RD_TRIG_OFF);
    volatile uint32_t *mgmt_status = (volatile uint32_t *)(bridge_base + MGMT_STATUS_OFF);
    volatile uint32_t *mgmt_rdata  = (volatile uint32_t *)(bridge_base + MGMT_RDATA_OFF);

    // Wait for any pending read to complete
    int timeout = 100000;
    while ((*mgmt_status & 2) && --timeout > 0)
        ;
    if (timeout == 0) {
        fprintf(stderr, "mgmt_read_reg: rd_pending timeout (STATUS=0x%08X)\n",
                *mgmt_status);
        return 0xFFFF;
    }

    *mgmt_addr = addr;
    *mgmt_rd = 1;  // triggers CDC read pulse

    // Wait for read to complete
    timeout = 100000;
    while ((*mgmt_status & 2) && --timeout > 0)
        ;
    if (timeout == 0) {
        fprintf(stderr, "mgmt_read_reg: rd_done timeout (STATUS=0x%08X)\n",
                *mgmt_status);
        return 0xFFFF;
    }

    return (uint16_t)(*mgmt_rdata & 0xFFFF);
}

static const char *ide_request_name(uint32_t req)
{
    switch (req) {
        case 0: return "idle";
        case 4: return "new_command";
        case 5: return "data_xfer";
        case 6: return "reset";
        default: return "unknown";
    }
}

static const char *fdd_request_name(uint32_t req)
{
    switch (req & 3) {
        case 0: return "idle";
        case 1: return "read";
        case 2: return "write";
        default: return "unknown";
    }
}

static int wait_for_ao486_ready(volatile uint8_t *base, const char *tag, int timeout_ms)
{
    volatile uint32_t *core_ctrl_reg = (volatile uint32_t *)(base + CORE_CTRL_OFF);

    for (int i = 0; i < timeout_ms; i++) {
        uint32_t diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);
        if ((diag >> 3) & 1)
            return 0;
        usleep(1000);
    }

    {
        uint32_t diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);
        uint32_t ctrl = *core_ctrl_reg;
        fprintf(stderr,
                "%s: ao486 did not come out of reset (CPU_DIAG=0x%03X CTRL=0x%08X)\n",
                tag, diag, ctrl);
    }
    return -1;
}

static void wait_for_mgmt_idle(volatile uint8_t *base, int timeout_ms)
{
    volatile uint32_t *mgmt_status = (volatile uint32_t *)(base + MGMT_STATUS_OFF);

    for (int i = 0; i < timeout_ms; i++) {
        if (((*mgmt_status) & 3u) == 0)
            return;
        usleep(1000);
    }
}

// ---- IDE service logic ----

static volatile sig_atomic_t ide_running = 1;
static int g_verbose = 0;  // --verbose enables per-command IDE/floppy logging

static void ide_sigint_handler(int sig)
{
    (void)sig;
    ide_running = 0;
}

struct ide_drive {
    FILE     *fp;
    uint32_t  total_sectors;
    uint16_t  cylinders;
    uint16_t  heads;
    uint16_t  spt;           // sectors per track
    uint16_t  log_cylinders; // set by INIT_DEV_PARAMS
    uint16_t  log_heads;
    uint16_t  log_spt;
    uint16_t  identify[256];
};

struct floppy_drive {
    FILE     *fp;
    uint32_t  total_sectors;
    uint16_t  cylinders;
    uint8_t   heads;
    uint8_t   spt;
    uint8_t   cmos_type;
    int       read_only;
};

struct ide_cmd {
    uint16_t reg[6];
    uint8_t  command;
    uint8_t  drv_head;
    uint8_t  features;
    uint8_t  sector_count;   // 0 means 256
    uint8_t  sector_num;
    uint16_t cylinder;
    int      is_lba;
    uint32_t lba;
};

static struct {
    uint32_t lba;
    int      sectors_left;
    int      is_write;       // 0 = read transfer, 1 = write transfer
    int      is_lba;         // 1 = LBA mode, 0 = CHS mode
    uint8_t  drv_head;       // original drv_head byte from command
    struct ide_drive *drv;   // drive that owns this transfer
} xfer_state;

static uint32_t ide0_get_request(volatile uint8_t *base)
{
    return (*(volatile uint32_t *)(base + MGMT_STATUS_OFF) >> 3) & 7;
}

static uint32_t ide1_get_request(volatile uint8_t *base)
{
    return (*(volatile uint32_t *)(base + MGMT_STATUS_OFF) >> 6) & 7;
}

static uint32_t fdd0_get_request(volatile uint8_t *base)
{
    return (*(volatile uint32_t *)(base + MGMT_STATUS_OFF) >> 9) & 3;
}

static void ide0_read_cmd(volatile uint8_t *base, struct ide_cmd *cmd)
{
    for (int i = 0; i < 6; i++)
        cmd->reg[i] = mgmt_read_reg(base, IDE0_REG(i));

    cmd->features     = (cmd->reg[0] >> 8) & 0xFF;
    cmd->sector_count = cmd->reg[1] & 0xFF;
    cmd->sector_num   = (cmd->reg[1] >> 8) & 0xFF;
    cmd->cylinder     = cmd->reg[2];
    cmd->drv_head     = cmd->reg[5] & 0xFF;
    cmd->command      = (cmd->reg[5] >> 8) & 0xFF;
    cmd->is_lba       = (cmd->drv_head >> 6) & 1;

    if (cmd->is_lba)
        cmd->lba = ((uint32_t)(cmd->drv_head & 0x0F) << 24) |
                   ((uint32_t)cmd->cylinder << 8) | cmd->sector_num;
    else
        cmd->lba = 0;
}

static void ide0_write_buffer(volatile uint8_t *base, const uint8_t *data)
{
    const uint16_t *w = (const uint16_t *)data;
    for (int i = 0; i < 256; i++)
        mgmt_write_reg(base, IDE0_REG(15), w[i]);
}

// ---------------------------------------------------------------------------
// ide_set_regs — Write ALL registers 0-5 in order, matching MiSTer's
// ide_set_regs() from ide.cpp.  This is the "fast path": registers and status
// are written FIRST, then the caller writes buffer data.  With fast_read
// enabled (ATA_STATUS_RDP / bit 13), the CPU is paused via n_data logic
// until buffer data is available — so the ordering is status, then buffer.
//
// MiSTer packs a 12-byte array as 6 uint16_t words written to regs 0-5:
//   reg0: {error,       io_size}
//   reg1: {sector,      sector_count}
//   reg2: {cylinder_hi, cylinder_lo}
//   reg3: {cyl[31:24],  cyl[23:16]}     (high order cylinder, for LBA48)
//   reg4: {pkt_io_hi,   pkt_io_lo}      (ATAPI packet size, 0 for HDD)
//   reg5: {status_byte, drv_head}
// ---------------------------------------------------------------------------
static void ide_set_regs(volatile uint8_t *base,
                          uint8_t io_size,      // blk_size low byte (1 = 256 words)
                          uint8_t error,
                          uint8_t sector_count,
                          uint8_t sector_num,
                          uint16_t cylinder,
                          uint8_t drv_head,
                          uint8_t status_byte)  // ATA status byte (0x40=RDY etc.)
{
    // Reg 0: {error, io_size}  — blk_size = {io_size, 8'h00}
    mgmt_write_reg(base, IDE0_REG(0), ((uint16_t)error << 8) | io_size);
    // Reg 1: {sector, sector_count}
    mgmt_write_reg(base, IDE0_REG(1), ((uint16_t)sector_num << 8) | sector_count);
    // Reg 2: {cylinder_high, cylinder_low}
    mgmt_write_reg(base, IDE0_REG(2), cylinder);
    // Reg 3: upper cylinder (LBA48, not used — write 0)
    mgmt_write_reg(base, IDE0_REG(3), 0x0000);
    // Reg 4: pkt_io_size (HDD = 0)
    mgmt_write_reg(base, IDE0_REG(4), 0x0000);
    // Reg 5: {status_byte, drv_head}  — this sets status, resets io_cnt, clears request
    mgmt_write_reg(base, IDE0_REG(5), ((uint16_t)status_byte << 8) | drv_head);
}

static void ide0_read_buffer(volatile uint8_t *base, uint8_t *data)
{
    uint16_t *w = (uint16_t *)data;
    for (int i = 0; i < 256; i++)
        w[i] = mgmt_read_reg(base, IDE0_REG(15));
}

// ---------------------------------------------------------------------------
// Channel-generic IDE helpers (for secondary channel / CD-ROM support)
// ---------------------------------------------------------------------------

static void ide_read_cmd_ch(volatile uint8_t *base, uint16_t chan,
                             struct ide_cmd *cmd)
{
    for (int i = 0; i < 6; i++)
        cmd->reg[i] = mgmt_read_reg(base, IDE_CH_REG(chan, i));

    cmd->features     = (cmd->reg[0] >> 8) & 0xFF;
    cmd->sector_count = cmd->reg[1] & 0xFF;
    cmd->sector_num   = (cmd->reg[1] >> 8) & 0xFF;
    cmd->cylinder     = cmd->reg[2];
    cmd->drv_head     = cmd->reg[5] & 0xFF;
    cmd->command      = (cmd->reg[5] >> 8) & 0xFF;
    cmd->is_lba       = (cmd->drv_head >> 6) & 1;

    if (cmd->is_lba)
        cmd->lba = ((uint32_t)(cmd->drv_head & 0x0F) << 24) |
                   ((uint32_t)cmd->cylinder << 8) | cmd->sector_num;
    else
        cmd->lba = 0;
}

static void ide_write_buffer_ch(volatile uint8_t *base, uint16_t chan,
                                 const uint8_t *data)
{
    const uint16_t *w = (const uint16_t *)data;
    for (int i = 0; i < 256; i++)
        mgmt_write_reg(base, IDE_CH_REG(chan, 15), w[i]);
}

static void ide_read_buffer_ch(volatile uint8_t *base, uint16_t chan,
                                uint8_t *data)
{
    uint16_t *w = (uint16_t *)data;
    for (int i = 0; i < 256; i++)
        w[i] = mgmt_read_reg(base, IDE_CH_REG(chan, 15));
}

// Channel-generic register write.  pkt_io_size=0 for ATA; for ATAPI, pass
// the exact word count and set io_size=0x80 so blk_size[15] triggers the
// reg4 override path in ide.v (lines 98-103).
static void ide_set_regs_ch(volatile uint8_t *base, uint16_t chan,
                             uint8_t io_size, uint8_t error,
                             uint8_t sector_count, uint8_t sector_num,
                             uint16_t cylinder, uint8_t drv_head,
                             uint16_t pkt_io_size, uint8_t status_byte)
{
    mgmt_write_reg(base, IDE_CH_REG(chan, 0), ((uint16_t)error << 8) | io_size);
    mgmt_write_reg(base, IDE_CH_REG(chan, 1), ((uint16_t)sector_num << 8) | sector_count);
    mgmt_write_reg(base, IDE_CH_REG(chan, 2), cylinder);
    mgmt_write_reg(base, IDE_CH_REG(chan, 3), 0x0000);
    mgmt_write_reg(base, IDE_CH_REG(chan, 4), pkt_io_size);
    mgmt_write_reg(base, IDE_CH_REG(chan, 5), ((uint16_t)status_byte << 8) | drv_head);
}

// ---------------------------------------------------------------------------
// CD-ROM (ATAPI on secondary channel) data structures
// ---------------------------------------------------------------------------

struct cdrom_drive {
    FILE     *fp;
    uint32_t  total_sectors;   // ISO sectors (2048 bytes each)
    uint16_t  identify[256];   // ATAPI IDENTIFY PACKET DEVICE response
    uint8_t   sense_key;
    uint8_t   asc;             // additional sense code
    uint8_t   ascq;            // additional sense code qualifier
    int       medium_present;
};

static struct cdrom_drive cdrom_drv;

enum {
    CDROM_STATE_IDLE,
    CDROM_STATE_RECV_CDB,      // waiting for 12-byte CDB from CPU
    CDROM_STATE_SEND_DATA,     // multi-sector read in progress
    CDROM_STATE_SHORT_RESP,    // short response sent, awaiting DATA_XFER for completion
};
static int cdrom_state = CDROM_STATE_IDLE;

static struct {
    uint32_t lba;
    int      sectors_left;     // CD sectors remaining (2048 bytes each)
} cdrom_xfer;

static void ata_pack_string(uint16_t *dst, const char *src, int nwords)
{
    for (int i = 0; i < nwords; i++) {
        char c0 = *src ? *src++ : ' ';
        char c1 = *src ? *src++ : ' ';
        dst[i] = ((uint16_t)(uint8_t)c0 << 8) | (uint8_t)c1;
    }
}

static void build_identify(struct ide_drive *drv)
{
    uint16_t *id = drv->identify;
    memset(id, 0, 512);

    // CHS geometry for IDENTIFY must match what CMOS reports to the BIOS.
    // CMOS caps: cylinders ≤ 1024, heads ≤ 16, spt ≤ 63.
    // Use the same capped values here so the BIOS sees consistent geometry.
    // LBA total_sectors remains accurate for LBA-mode access.
    uint16_t chs_cyl = drv->cylinders;
    uint16_t chs_hds = drv->heads;
    uint16_t chs_spt = drv->spt;
    if (chs_cyl > 1024) chs_cyl = 1024;
    if (chs_hds > 16)   chs_hds = 16;
    if (chs_spt > 63)   chs_spt = 63;

    id[0]  = 0x0040;                                    // fixed media
    id[1]  = chs_cyl;                                   // physical cylinders
    id[3]  = chs_hds;                                   // physical heads
    id[4]  = (uint16_t)(512 * chs_spt);                 // bytes per track
    id[5]  = 512;                                       // bytes per sector
    id[6]  = chs_spt;                                   // sectors per track
    ata_pack_string(&id[10], "BXHD0011            ", 10); // MiSTer serial
    id[20] = 3;                                         // buffer type
    id[21] = 512;                                       // cache size
    id[22] = 4;                                         // ECC bytes
    // words 23-26: firmware revision (MiSTer leaves as 0)
    ata_pack_string(&id[27], "HDmodel                             ", 20); // MiSTer model
    id[47] = 16;                                        // max multiple sectors (MiSTer: 16)
    id[48] = 1;                                         // dword IO supported
    id[49] = 1 << 9;                                    // LBA supported
    id[51] = 0x0200;                                    // PIO mode 2 timing
    id[52] = 0x0200;                                    // PIO mode 2 timing
    id[53] = 0x0007;                                    // words 54-58, 64-70, 88 valid
    id[54] = chs_cyl;                                   // current cylinders
    id[55] = chs_hds;                                   // current heads
    id[56] = chs_spt;                                   // current sectors per track
    id[57] = drv->total_sectors & 0xFFFF;               // current capacity (low)
    id[58] = (drv->total_sectors >> 16) & 0xFFFF;       // current capacity (high)
    id[60] = drv->total_sectors & 0xFFFF;               // total LBA sectors (low)
    id[61] = (drv->total_sectors >> 16) & 0xFFFF;       // total LBA sectors (high)
    id[65] = 120; id[66] = 120; id[67] = 120; id[68] = 120; // DMA timing (MiSTer)
    id[80] = 0x007E;                                    // ATA-1 through ATA-6
    id[82] = 1 << 14;                                   // supported commands (MiSTer)
    id[83] = (1 << 14) | (1 << 13) | (1 << 12) | (1 << 10); // MiSTer: flush ext, flush, LBA48
    id[84] = 1 << 14;                                   // supported (required bit)
    id[85] = 1 << 14;                                   // enabled (MiSTer)
    id[86] = (1 << 14) | (1 << 13) | (1 << 12) | (1 << 10); // enabled (MiSTer)
    id[87] = 1 << 14;                                   // enabled (required bit)
    id[93] = 1 | (1 << 14) | 0x2000;                   // hw reset result (MiSTer)
    id[100] = drv->total_sectors & 0xFFFF;              // LBA-48 total sectors
    id[101] = (drv->total_sectors >> 16) & 0xFFFF;
}

// ---------------------------------------------------------------------------
// ATAPI IDENTIFY PACKET DEVICE response for CD-ROM
// ---------------------------------------------------------------------------
static void build_atapi_identify(struct cdrom_drive *drv)
{
    uint16_t *id = drv->identify;
    memset(id, 0, 512);

    // Word 0: ATAPI device, CD-ROM, removable, 12-byte command packet, DRQ within 3ms
    // Bits [15:14]=10 (ATAPI), [12:8]=00101 (CD-ROM), [7]=1 (removable),
    // [6:5]=00 (DRQ <=3ms), [1:0]=00 (12-byte CDB)
    id[0]  = 0x8580;
    ata_pack_string(&id[10], "ao486CD0            ", 10);   // serial
    ata_pack_string(&id[23], "1.0     ", 4);                // firmware rev
    ata_pack_string(&id[27], "ao486 Virtual CD-ROM                ", 20); // model
    id[49] = 1 << 9;                                        // LBA supported
    id[53] = 0x0006;                                        // words 64-70, 88 valid
    id[63] = 0x0007;                                        // multiword DMA modes (informational)
    id[80] = 0x007E;                                        // ATA/ATAPI-6
    id[82] = (1 << 4);                                      // removable media feature set
    id[85] = (1 << 4);                                      // removable media enabled
}

static int open_cdrom_image(const char *path, struct cdrom_drive *drv)
{
    memset(drv, 0, sizeof(*drv));
    if (!path || !path[0]) return 0;  // no image — leave fp=NULL

    drv->fp = fopen(path, "rb");
    if (!drv->fp) {
        fprintf(stderr, "Cannot open CD-ROM image '%s': %s\n", path, strerror(errno));
        return -1;
    }

    fseek(drv->fp, 0, SEEK_END);
    long fsize = ftell(drv->fp);
    fseek(drv->fp, 0, SEEK_SET);

    if (fsize <= 0) {
        fprintf(stderr, "CD-ROM image '%s' is empty\n", path);
        fclose(drv->fp); drv->fp = NULL;
        return -1;
    }

    if (fsize % 2048 != 0) {
        fprintf(stderr, "CD-ROM image '%s' size (%ld) is not a multiple of 2048 — not a valid ISO\n",
                path, fsize);
        fclose(drv->fp); drv->fp = NULL;
        return -1;
    }

    drv->total_sectors = (uint32_t)(fsize / 2048);
    drv->medium_present = 1;
    drv->sense_key = 0;
    drv->asc = 0;
    drv->ascq = 0;
    build_atapi_identify(drv);

    printf("CD-ROM: '%s' %uMB (%u sectors)\n", path,
           (unsigned)(fsize / (1024 * 1024)), drv->total_sectors);
    return 0;
}

// ---------------------------------------------------------------------------
// CMOS/RTC initialization — tell the BIOS that an HDD is present
//
// Values match MiSTer rtc/main_plugin.cpp CMOS array.
// Type 47 (user-defined), CHS capped to 1024/16/63, control byte 0xC8,
// translation mode 0 (NONE).
// ---------------------------------------------------------------------------
static void init_cmos_hdd(volatile uint8_t *base, const struct ide_drive *drv0,
                          const struct ide_drive *drv1)
{
    int have_drv0 = drv0 && drv0->fp;
    int have_drv1 = drv1 && drv1->fp;

    // 0x12: HDD type byte — upper nibble=drive0, lower nibble=drive1
    //       0x0F = type 47 (user-defined), 0x00 = not present
    uint8_t type_byte = (have_drv0 ? 0xF0 : 0x00) | (have_drv1 ? 0x0F : 0x00);
    printf("CMOS HDD: type_byte=0x%02X (drv0=%d drv1=%d)\n", type_byte, have_drv0, have_drv1);
    mgmt_write_reg(base, RTC_REG(0x12), type_byte);

    // 0x19: Extended type for drive 0
    mgmt_write_reg(base, RTC_REG(0x19), have_drv0 ? 47 : 0);
    // 0x1A: Extended type for drive 1
    mgmt_write_reg(base, RTC_REG(0x1A), have_drv1 ? 47 : 0);

    // Type 47 drive 0 parameters (CMOS 0x1B-0x23)
    if (have_drv0) {
        uint16_t cyl = drv0->cylinders;
        uint8_t  hds = drv0->heads;
        uint8_t  spt = drv0->spt;
        if (cyl > 1024) cyl = 1024;
        if (hds > 16)   hds = 16;
        if (spt > 63)   spt = 63;
        mgmt_write_reg(base, RTC_REG(0x1B), cyl & 0xFF);
        mgmt_write_reg(base, RTC_REG(0x1C), (cyl >> 8) & 0xFF);
        mgmt_write_reg(base, RTC_REG(0x1D), hds);
        mgmt_write_reg(base, RTC_REG(0x1E), 0xFF);
        mgmt_write_reg(base, RTC_REG(0x1F), 0xFF);
        mgmt_write_reg(base, RTC_REG(0x20), 0xC8);
        mgmt_write_reg(base, RTC_REG(0x21), cyl & 0xFF);
        mgmt_write_reg(base, RTC_REG(0x22), (cyl >> 8) & 0xFF);
        mgmt_write_reg(base, RTC_REG(0x23), spt);
    }

    // Type 47 drive 1 parameters (CMOS 0x24-0x2C)
    if (have_drv1) {
        uint16_t cyl = drv1->cylinders;
        uint8_t  hds = drv1->heads;
        uint8_t  spt = drv1->spt;
        if (cyl > 1024) cyl = 1024;
        if (hds > 16)   hds = 16;
        if (spt > 63)   spt = 63;
        mgmt_write_reg(base, RTC_REG(0x24), cyl & 0xFF);
        mgmt_write_reg(base, RTC_REG(0x25), (cyl >> 8) & 0xFF);
        mgmt_write_reg(base, RTC_REG(0x26), hds);
        mgmt_write_reg(base, RTC_REG(0x27), 0xFF);
        mgmt_write_reg(base, RTC_REG(0x28), 0xFF);
        mgmt_write_reg(base, RTC_REG(0x29), 0xC8);
        mgmt_write_reg(base, RTC_REG(0x2A), cyl & 0xFF);
        mgmt_write_reg(base, RTC_REG(0x2B), (cyl >> 8) & 0xFF);
        mgmt_write_reg(base, RTC_REG(0x2C), spt);
    }

    // CMOS 0x39: ATA translation policy.
    // bits [3:0] = drive 0, bits [7:4] = drive 1
    // 0=NONE, 1=LBA
    uint8_t xlat = (have_drv0 ? 0x01 : 0x00) | (have_drv1 ? 0x10 : 0x00);
    mgmt_write_reg(base, RTC_REG(0x39), xlat);
}

// ---------------------------------------------------------------------------
// CMOS memory size — matches MiSTer rtc/main_plugin.cpp CMOS array.
//
// MiSTer hardcodes 128MB total (base 640KB + 63MB ext + 112MB above 16M).
// Values taken directly from the MiSTer CMOS initialization array.
// ---------------------------------------------------------------------------
static void init_cmos_memory(volatile uint8_t *base)
{
    // All CMOS memory values derived from the carveout constants above.
    // CMOS reports usable extended memory ending at USABLE_EXT_MEM_END.
    // The --himem parameter stays large so the CPU can physically access
    // the hidden SVGA VRAM region via banked DISPI writes.

    // 0x15-0x16: base memory = 640 KB (0x0280)
    mgmt_write_reg(base, RTC_REG(0x15), 0x80);
    mgmt_write_reg(base, RTC_REG(0x16), 0x02);

    // 0x17-0x18: extended memory above 1M in KB
    {
        uint32_t ext_kb = (USABLE_EXT_MEM_END - 0x00100000u) / 1024;
        mgmt_write_reg(base, RTC_REG(0x17), ext_kb & 0xFF);
        mgmt_write_reg(base, RTC_REG(0x18), (ext_kb >> 8) & 0xFF);

        // 0x30-0x31: mirror of 0x17-0x18
        mgmt_write_reg(base, RTC_REG(0x30), ext_kb & 0xFF);
        mgmt_write_reg(base, RTC_REG(0x31), (ext_kb >> 8) & 0xFF);
    }

    // 0x34-0x35: memory above 16M in 64KB units
    {
        uint32_t above_16m_blocks = 0;
        if (USABLE_EXT_MEM_END > 0x01000000u)
            above_16m_blocks = (USABLE_EXT_MEM_END - 0x01000000u) / 65536;
        mgmt_write_reg(base, RTC_REG(0x34), above_16m_blocks & 0xFF);
        mgmt_write_reg(base, RTC_REG(0x35), (above_16m_blocks >> 8) & 0xFF);
    }

    // Sanity check: usable RAM must not overlap VRAM or capture FB
    if (USABLE_EXT_MEM_END > SVGA_VRAM_BASE) {
        fprintf(stderr, "FATAL: usable RAM (0x%08X) overlaps SVGA VRAM (0x%08X)!\n",
                USABLE_EXT_MEM_END, SVGA_VRAM_BASE);
    }
    if (SVGA_VRAM_BASE + SVGA_VRAM_SIZE > CAPTURE_FB_BASE_ADDR) {
        fprintf(stderr, "FATAL: SVGA VRAM end (0x%08X) overlaps capture FB (0x%08X)!\n",
                SVGA_VRAM_BASE + SVGA_VRAM_SIZE, CAPTURE_FB_BASE_ADDR);
    }
}

static void init_cmos_floppy(volatile uint8_t *base,
                             const struct floppy_drive *drv_a,
                             const struct floppy_drive *drv_b)
{
    uint8_t type_a = (drv_a && drv_a->fp) ? drv_a->cmos_type : 0;
    uint8_t type_b = (drv_b && drv_b->fp) ? drv_b->cmos_type : 0;

    // CMOS 0x10: upper nibble = drive A type, lower nibble = drive B type
    uint8_t reg10 = (uint8_t)((type_a << 4) | type_b);

    // CMOS 0x14 equipment byte: bit0=floppy present, bits7:6=num_drives-1
    int num_drives = (type_a ? 1 : 0) + (type_b ? 1 : 0);
    uint8_t reg14;
    if (num_drives == 2)
        reg14 = 0x4D;  // 2 drives: bits7:6=01, bit0=1
    else if (num_drives == 1)
        reg14 = 0x0D;  // 1 drive: bits7:6=00, bit0=1
    else
        reg14 = 0x0C;  // 0 drives: bit0=0

    mgmt_write_reg(base, RTC_REG(0x10), reg10);
    mgmt_write_reg(base, RTC_REG(0x14), reg14);
}

static int open_floppy_image(const char *image_path, struct floppy_drive *drv)
{
    memset(drv, 0, sizeof(*drv));

    drv->fp = fopen(image_path, "r+b");
    if (!drv->fp) {
        drv->fp = fopen(image_path, "rb");
        if (!drv->fp) {
            fprintf(stderr, "Cannot open '%s': %s\n", image_path, strerror(errno));
            return 1;
        }
        drv->read_only = 1;
    }

    fseek(drv->fp, 0, SEEK_END);
    long fsize = ftell(drv->fp);
    fseek(drv->fp, 0, SEEK_SET);

    if (fsize <= 0 || (fsize & 511) != 0) {
        fprintf(stderr, "Floppy image '%s' has invalid size %ld\n", image_path, fsize);
        fclose(drv->fp);
        drv->fp = NULL;
        return 1;
    }

    drv->total_sectors = (uint32_t)(fsize / 512);

    switch (fsize) {
        case 163840:
            drv->cylinders = 40; drv->heads = 1; drv->spt = 8;  drv->cmos_type = 6; break;
        case 184320:
            drv->cylinders = 40; drv->heads = 1; drv->spt = 9;  drv->cmos_type = 7; break;
        case 327680:
            drv->cylinders = 40; drv->heads = 2; drv->spt = 8;  drv->cmos_type = 8; break;
        case 368640:
            drv->cylinders = 40; drv->heads = 2; drv->spt = 9;  drv->cmos_type = 1; break;
        case 737280:
            drv->cylinders = 80; drv->heads = 2; drv->spt = 9;  drv->cmos_type = 3; break;
        case 1228800:
            drv->cylinders = 80; drv->heads = 2; drv->spt = 15; drv->cmos_type = 2; break;
        case 1474560:
            drv->cylinders = 80; drv->heads = 2; drv->spt = 18; drv->cmos_type = 4; break;
        case 2949120:
            drv->cylinders = 80; drv->heads = 2; drv->spt = 36; drv->cmos_type = 5; break;
        default:
            fprintf(stderr,
                    "Unsupported floppy image size %ld for '%s'\n"
                    "Supported sizes: 160K, 180K, 320K, 360K, 720K, 1.2M, 1.44M, 2.88M\n",
                    fsize, image_path);
            fclose(drv->fp);
            drv->fp = NULL;
            return 1;
    }

    printf("FDD: '%s' %uKB\n", image_path, drv->total_sectors / 2);
    return 0;
}

static void configure_floppy_drive(volatile uint8_t *base, const struct floppy_drive *drv, int drive_idx)
{
    // drive_idx 0 = drive A (FDD0_REG), 1 = drive B (FDD1_REG)
    // floppy.v: mgmt_fddn = mgmt_address[7] — FDD0=0xF200, FDD1=0xF280
    uint16_t r = drive_idx ? 0xF280 : 0xF200;
    mgmt_write_reg(base, r | 0, 1);
    mgmt_write_reg(base, r | 1, drv->read_only ? 1 : 0);
    mgmt_write_reg(base, r | 2, drv->cylinders);
    mgmt_write_reg(base, r | 3, drv->spt);
    mgmt_write_reg(base, r | 4, (uint16_t)drv->total_sectors);
    mgmt_write_reg(base, r | 5, drv->heads);
}

struct floppy_log_state {
    uint32_t run_req;
    uint32_t run_sel;
    uint32_t run_start_sector;
    uint32_t run_end_sector;
    uint32_t run_count;
    int have_run;
};

static void floppy_log_flush(struct floppy_log_state *st)
{
    if (!st->have_run)
        return;
    if (g_verbose) {
        const char *op = (st->run_req == 1) ? "READ" : "WRITE";
        if (st->run_count == 1)
            printf("FDD: %s sel=%u sector=%u\n", op, st->run_sel, st->run_start_sector);
        else
            printf("FDD: %s sel=%u sectors=%u-%u (%u)\n", op, st->run_sel,
                   st->run_start_sector, st->run_end_sector, st->run_count);
    }
    st->have_run = 0;
    st->run_count = 0;
}

static void floppy_log_request(struct floppy_log_state *st,
                               uint32_t req, uint32_t sel, uint32_t sector)
{
    if (req != 1 && req != 2)
        return;

    if (st->have_run &&
        st->run_req == req &&
        st->run_sel == sel &&
        sector == st->run_end_sector + 1) {
        st->run_end_sector = sector;
        st->run_count++;
        return;
    }

    floppy_log_flush(st);

    st->run_req = req;
    st->run_sel = sel;
    st->run_start_sector = sector;
    st->run_end_sector = sector;
    st->run_count = 1;
    st->have_run = 1;
}

static int handle_floppy_request(volatile uint8_t *base,
                                 struct floppy_drive *drv_a,
                                 struct floppy_drive *drv_b,
                                 struct floppy_log_state *log_state)
{
    uint8_t buf[512];
    uint16_t info = mgmt_read_reg(base, FDD0_REG(0));
    uint32_t req = fdd0_get_request(base);
    uint32_t sel = (info >> 15) & 1u;
    uint32_t sector = info & 0x7FFFu;

    // Route to correct drive based on sel bit (floppy.v selected_drive[0])
    struct floppy_drive *drv = sel ? drv_b : drv_a;
    uint16_t fdd_reg = sel ? 0xF280 : 0xF200;

    if (!drv || !drv->fp) {
        // Drive not present — still need to ack the request by reading/writing data reg
        if (req == 1) {
            memset(buf, 0, sizeof(buf));
            for (int i = 0; i < 512; i++)
                mgmt_write_reg(base, fdd_reg | 0xF, buf[i]);
        } else if (req == 2) {
            for (int i = 0; i < 512; i++)
                (void)mgmt_read_reg(base, fdd_reg | 0xF);
        }
        return 0;
    }

    if (sector >= drv->total_sectors) {
        fprintf(stderr, "FDD%u: sector %u out of range (total=%u)\n",
                sel, sector, drv->total_sectors);
        sector = drv->total_sectors ? (drv->total_sectors - 1) : 0;
    }

    if (req == 1) {
        floppy_log_request(log_state, req, sel, sector);
        memset(buf, 0, sizeof(buf));
        fseek(drv->fp, (off_t)sector * 512, SEEK_SET);
        size_t got = fread(buf, 1, sizeof(buf), drv->fp);
        if (got < sizeof(buf))
            memset(buf + got, 0, sizeof(buf) - got);

        for (int i = 0; i < 512; i++)
            mgmt_write_reg(base, fdd_reg | 0xF, buf[i]);
        return 0;
    }

    if (req == 2) {
        floppy_log_request(log_state, req, sel, sector);
        for (int i = 0; i < 512; i++)
            buf[i] = (uint8_t)mgmt_read_reg(base, fdd_reg | 0xF);

        if (!drv->read_only) {
            fseek(drv->fp, (off_t)sector * 512, SEEK_SET);
            if (fwrite(buf, 1, sizeof(buf), drv->fp) != sizeof(buf)) {
                fprintf(stderr, "FDD%u: short write to sector %u\n", sel, sector);
                return 1;
            }
            fflush(drv->fp);
        }
        return 0;
    }

    fprintf(stderr, "FDD: unexpected request %u (%s)\n", req, fdd_request_name(req));
    return 1;
}

static void send_next_sector(volatile uint8_t *base, struct ide_drive *drv)
{
    uint8_t buf[512];

    off_t offset = (off_t)xfer_state.lba * 512;
    fseek(drv->fp, offset, SEEK_SET);
    size_t got = fread(buf, 1, 512, drv->fp);
    if (got < 512)
        memset(buf + got, 0, 512 - got);

    xfer_state.lba++;
    xfer_state.sectors_left--;

    // Print MBR signature for LBA 0 reads (diagnostic)
    if (xfer_state.lba == 1 && offset == 0) {
        uint16_t sig = (uint16_t)buf[510] | ((uint16_t)buf[511] << 8);
        if (g_verbose) printf("IDE: MBR sig=0x%04X (expect 0xAA55)\n", sig);
    }

    // Compute task file register values for current position
    uint8_t sec_cnt = (uint8_t)xfer_state.sectors_left;
    uint8_t sec_num;
    uint16_t cyl;
    uint8_t head;
    uint32_t cur = xfer_state.lba ? xfer_state.lba - 1 : 0;
    if (xfer_state.is_lba) {
        sec_num = cur & 0xFF;
        cyl     = (cur >> 8) & 0xFFFF;
        head    = ((cur >> 24) & 0x0F) | 0xE0;
    } else {
        uint16_t h = drv->log_heads ? drv->log_heads : drv->heads;
        uint16_t s = drv->log_spt   ? drv->log_spt   : drv->spt;
        uint32_t hspt = (uint32_t)h * s;
        cyl     = hspt ? cur / hspt : 0;
        uint32_t rem = hspt ? cur % hspt : 0;
        head    = s ? (rem / s) : 0;
        sec_num = s ? (rem % s) + 1 : 1;
        head   |= 0xA0;
    }

    // Status: RDP(fast_read)|RDY|DSC|DRQ|IRQ, plus END if last sector
    uint8_t st = 0x7C;  // RDP|RDY|DSC|DRQ|IRQ
    if (xfer_state.sectors_left == 0)
        st |= 0x02;     // END (last_read)

    // Regs FIRST (sets DRQ+fast_read, resets io_cnt+mgmt_cnt),
    // then buffer (mgmt_cnt increments, CPU unpauses progressively via n_data)
    ide_set_regs(base, 1, 0, sec_cnt, sec_num, cyl, head, st);
    ide0_write_buffer(base, buf);

    if (g_verbose) printf("IDE: sector sent LBA=%u left=%d st=0x%02X\n",
           xfer_state.lba - 1, xfer_state.sectors_left, st);
}

static void recv_next_sector(volatile uint8_t *base, struct ide_drive *drv)
{
    uint8_t buf[512];

    // Reset mgmt_cnt by reading a non-15 register, then read buffer
    mgmt_read_reg(base, IDE0_REG(0));
    ide0_read_buffer(base, buf);

    off_t offset = (off_t)xfer_state.lba * 512;
    fseek(drv->fp, offset, SEEK_SET);
    if (fwrite(buf, 1, 512, drv->fp) != 512)
        fprintf(stderr, "IDE: WRITE short write at LBA %u\n", xfer_state.lba);
    fflush(drv->fp);

    xfer_state.lba++;
    xfer_state.sectors_left--;

    // Compute updated register values
    uint8_t sec_cnt = (uint8_t)xfer_state.sectors_left;
    uint8_t sec_num;
    uint16_t cyl;
    uint8_t head;
    uint32_t next = xfer_state.lba ? xfer_state.lba - 1 : 0;
    if (xfer_state.is_lba) {
        sec_num = next & 0xFF;
        cyl     = (next >> 8) & 0xFFFF;
        head    = ((next >> 24) & 0x0F) | 0xE0;
    } else {
        uint16_t h = drv->log_heads ? drv->log_heads : drv->heads;
        uint16_t s = drv->log_spt   ? drv->log_spt   : drv->spt;
        uint32_t hspt = (uint32_t)h * s;
        cyl     = hspt ? next / hspt : 0;
        uint32_t rem = hspt ? next % hspt : 0;
        head    = s ? (rem / s) : 0;
        sec_num = s ? (rem % s) + 1 : 1;
        head   |= 0xA0;
    }

    if (xfer_state.sectors_left > 0) {
        // More sectors — DRQ for next sector (no fast_read for writes)
        uint8_t st = 0x40 | 0x10 | 0x08 | 0x04;  // RDY|DSC|DRQ|IRQ
        ide_set_regs(base, 1, 0, sec_cnt, sec_num, cyl, head, st);
    } else {
        // All sectors received — done (no DRQ)
        uint8_t st = 0x40 | 0x10 | 0x04;  // RDY|DSC|IRQ
        ide_set_regs(base, 1, 0, sec_cnt, sec_num, cyl, head, st);
    }
}

static void handle_identify(volatile uint8_t *base, struct ide_drive *drv)
{
    // Buffer FIRST, regs second.  IDENTIFY doesn't use FAST_READ, so
    // the no_data flow can't protect the CPU from reading stale dpram.
    // Writing the buffer before setting DRQ ensures the BIOS reads
    // correct data — BSY stays high (from the command write) until
    // ide_set_regs writes reg 5, so the CPU is polling BSY the whole
    // time the buffer is being filled.
    ide0_write_buffer(base, (const uint8_t *)drv->identify);
    // Status: RDY|DSC|DRQ|IRQ|END = 0x5E — clears BSY, sets DRQ
    ide_set_regs(base, 1, 0, 0, 1, 0, 0xA0, 0x5E);

    // Readback-verify: read first 4 words from dpram via mgmt to confirm
    // buffer was written correctly.  After ide_set_regs, mgmt_cnt=0 so
    // reading reg 15 (default address) returns dpram[0], [1], ...
    // Each mgmt_read increments mgmt_cnt, but this doesn't affect the CPU
    // which reads via the separate port B.
    uint16_t rb[4];
    for (int i = 0; i < 4; i++)
        rb[i] = mgmt_read_reg(base, IDE0_REG(15));
    int verify_ok = (rb[0] == drv->identify[0] && rb[1] == drv->identify[1] &&
                     rb[2] == drv->identify[2] && rb[3] == drv->identify[3]);
    if (g_verbose) printf("IDE: IDENTIFY done (%u words) buf[0-3]=%04X,%04X,%04X,%04X %s\n",
           256, rb[0], rb[1], rb[2], rb[3], verify_ok ? "OK" : "MISMATCH!");
    if (!verify_ok) {
        printf("IDE:   expected: %04X,%04X,%04X,%04X\n",
               drv->identify[0], drv->identify[1], drv->identify[2], drv->identify[3]);
    }
}

static void handle_read_sectors(volatile uint8_t *base, struct ide_drive *drv,
                                 const struct ide_cmd *cmd)
{
    int count = cmd->sector_count ? cmd->sector_count : 256;
    uint32_t lba;

    if (cmd->is_lba) {
        lba = cmd->lba;
    } else {
        uint16_t h = drv->log_heads ? drv->log_heads : drv->heads;
        uint16_t s = drv->log_spt   ? drv->log_spt   : drv->spt;
        lba = ((uint32_t)cmd->cylinder * h * s) +
              ((uint32_t)(cmd->drv_head & 0x0F) * s) +
              (cmd->sector_num - 1);
    }

    if (lba + count > drv->total_sectors) {
        printf("IDE: READ out of range LBA=%u cnt=%d total=%u\n",
               lba, count, drv->total_sectors);
        mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY | IDE_ST_ERR | IDE_ST_IRQ);
        return;
    }

    if (g_verbose) printf("IDE: READ LBA=%u cnt=%d\n", lba, count);

    xfer_state.lba = lba;
    xfer_state.sectors_left = count;
    xfer_state.is_write = 0;
    xfer_state.is_lba = cmd->is_lba;
    xfer_state.drv_head = cmd->drv_head;
    xfer_state.drv = drv;
    send_next_sector(base, drv);
}

static void handle_write_sectors(volatile uint8_t *base, struct ide_drive *drv,
                                  const struct ide_cmd *cmd)
{
    int count = cmd->sector_count ? cmd->sector_count : 256;
    uint32_t lba;

    if (cmd->is_lba) {
        lba = cmd->lba;
    } else {
        uint16_t h = drv->log_heads ? drv->log_heads : drv->heads;
        uint16_t s = drv->log_spt   ? drv->log_spt   : drv->spt;
        lba = ((uint32_t)cmd->cylinder * h * s) +
              ((uint32_t)(cmd->drv_head & 0x0F) * s) +
              (cmd->sector_num - 1);
    }

    if (lba + count > drv->total_sectors) {
        printf("IDE: WRITE out of range LBA=%u cnt=%d total=%u\n",
               lba, count, drv->total_sectors);
        mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY | IDE_ST_ERR | IDE_ST_IRQ);
        return;
    }

    xfer_state.lba = lba;
    xfer_state.sectors_left = count;
    xfer_state.is_write = 1;
    xfer_state.is_lba = cmd->is_lba;
    xfer_state.drv_head = cmd->drv_head;
    xfer_state.drv = drv;

    // Tell the CPU we're ready to receive data (DRQ, no data loaded)
    // For writes, no fast_read needed (CPU sends data, not reads)
    uint8_t head = cmd->is_lba
        ? (0xE0 | (cmd->drv_head & 0x1F))
        : (0xA0 | (cmd->drv_head & 0x1F));
    uint8_t st = 0x40 | 0x10 | 0x08 | 0x04;  // RDY|DSC|DRQ|IRQ
    ide_set_regs(base, 1, 0, count & 0xFF, cmd->sector_num, cmd->cylinder, head, st);
}

static void handle_init_dev_params(volatile uint8_t *base, struct ide_drive *drv,
                                    const struct ide_cmd *cmd)
{
    drv->log_spt   = cmd->sector_count;
    drv->log_heads = (cmd->drv_head & 0x0F) + 1;
    if (drv->log_spt && drv->log_heads)
        drv->log_cylinders = drv->total_sectors / (drv->log_heads * drv->log_spt);

    mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY | IDE_ST_IRQ);
}

static void handle_new_command(volatile uint8_t *base, struct ide_drive *drv0,
                               struct ide_drive *drv1)
{
    struct ide_cmd cmd;
    ide0_read_cmd(base, &cmd);

    // Select the target drive based on bit 4 of drv_head
    int drv_sel = (cmd.drv_head >> 4) & 1;
    struct ide_drive *drv = drv_sel ? drv1 : drv0;

    // No disk image loaded for selected drive — abort
    if (!drv || !drv->fp) {
        if (cmd.command == ATA_CMD_IDENTIFY) {
            // Return empty IDENTIFY so BIOS doesn't BX_PANIC
            printf("IDE: drive %d IDENTIFY — no image, returning empty\n", drv_sel);
            uint8_t empty[512];
            memset(empty, 0, sizeof(empty));
            ide0_write_buffer(base, empty);
            ide_set_regs(base, 1, 0, 0, 1, 0, cmd.drv_head, 0x5E);
        } else {
            printf("IDE: cmd 0x%02X to drive %d, no image — aborting\n",
                   cmd.command, drv_sel);
            ide_set_regs(base, 1, 0x04, 0, 0, 0, cmd.drv_head, 0x45);
        }
        return;
    }

    if (g_verbose) printf("IDE: cmd=0x%02X drv=%d lba_mode=%d sec=%u cyl=%u head=0x%02X cnt=%u\n",
           cmd.command, (cmd.drv_head >> 4) & 1, cmd.is_lba,
           cmd.sector_num, cmd.cylinder, cmd.drv_head, cmd.sector_count);

    switch (cmd.command) {
    case ATA_CMD_IDENTIFY:
        handle_identify(base, drv);
        break;
    case ATA_CMD_READ_SECTORS:
        handle_read_sectors(base, drv, &cmd);
        break;
    case ATA_CMD_WRITE_SECTORS:
        handle_write_sectors(base, drv, &cmd);
        break;
    case ATA_CMD_INIT_DEV_PARAMS:
        handle_init_dev_params(base, drv, &cmd);
        break;
    case ATA_CMD_SET_FEATURES:
    case ATA_CMD_IDLE_IMMEDIATE:
    case ATA_CMD_SET_MULTIPLE:
        mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY | IDE_ST_IRQ);
        break;
    default:
        // RECALIBRATE is 0x10-0x1F
        if ((cmd.command & 0xF0) == 0x10) {
            mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY | IDE_ST_DSC | IDE_ST_IRQ);
            break;
        }
        printf("IDE: unsupported cmd 0x%02X, aborting\n", cmd.command);
        mgmt_write_reg(base, IDE0_REG(0), 0x0401);  // error = ABRT
        mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY | IDE_ST_ERR | IDE_ST_IRQ | (cmd.drv_head & 0xFF));
        break;
    }
}

static void handle_data_xfer(volatile uint8_t *base)
{
    struct ide_drive *drv = xfer_state.drv;
    if (g_verbose) printf("IDE: data_xfer (is_write=%d, sectors_left=%d)\n",
           xfer_state.is_write, xfer_state.sectors_left);
    if (!drv || !drv->fp) {
        printf("IDE: data_xfer but no drive — aborting\n");
        mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY | IDE_ST_ERR | IDE_ST_IRQ);
        return;
    }
    if (xfer_state.is_write) {
        recv_next_sector(base, drv);
    } else {
        if (xfer_state.sectors_left > 0)
            send_next_sector(base, drv);
        else
            mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY);
    }
}

static int ide_service_loop(volatile uint8_t *base, const char *image_path,
                            int do_reset)
{
    struct ide_drive drv;
    memset(&drv, 0, sizeof(drv));

    drv.fp = fopen(image_path, "r+b");
    if (!drv.fp) {
        fprintf(stderr, "Cannot open '%s': %s\n", image_path, strerror(errno));
        return 1;
    }

    fseek(drv.fp, 0, SEEK_END);
    long fsize = ftell(drv.fp);
    fseek(drv.fp, 0, SEEK_SET);

    if (fsize <= 0) {
        fprintf(stderr, "Image '%s' is empty\n", image_path);
        fclose(drv.fp);
        return 1;
    }

    drv.total_sectors = (uint32_t)(fsize / 512);

    // Verify file is readable: read first sector
    {
        uint8_t probe[512];
        size_t got = fread(probe, 1, 512, drv.fp);
        fseek(drv.fp, 0, SEEK_SET);
        int all_zero = 1;
        for (size_t i = 0; i < got && all_zero; i++)
            if (probe[i]) all_zero = 0;
        printf("IDE: image verify: size=%ld bytes (%u sectors), "
               "sector0 read=%zu bytes, %s\n",
               fsize, drv.total_sectors, got,
               got == 0 ? "FAILED" : all_zero ? "all-zeros (blank)" : "has data");
    }

    // Guess geometry from image size
    if (fsize == 1474560) {
        // 1.44MB floppy
        drv.cylinders = 80;
        drv.heads = 2;
        drv.spt = 18;
    } else {
        // Generic: assume 16 heads, 63 spt (standard for small HDD images)
        drv.spt = 63;
        drv.heads = 16;
        drv.cylinders = drv.total_sectors / (drv.heads * drv.spt);
        if (drv.cylinders == 0) drv.cylinders = 1;
    }

    drv.log_cylinders = drv.cylinders;
    drv.log_heads = drv.heads;
    drv.log_spt = drv.spt;

    build_identify(&drv);

    printf("IDE service: '%s' (%u sectors, C=%u H=%u S=%u)\n",
           image_path, drv.total_sectors, drv.cylinders, drv.heads, drv.spt);

    volatile uint32_t *core_ctrl_reg = (volatile uint32_t *)(base + CORE_CTRL_OFF);
    uint32_t ctrl = *core_ctrl_reg;

    // Pre-flight: verify rom_loaded is set (required for ao486 to leave reset)
    uint32_t diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);
    printf("IDE: CORE_CTRL=0x%08X [reset=%u rom_loaded=%u]\n",
           ctrl, ctrl & 1, (ctrl >> 1) & 1);
    printf("IDE: CPU_DIAG=0x%03X [deassert=%u pll=%u rom=%u rst=%u]\n",
           diag, (diag >> 3) & 1, (diag >> 2) & 1, (diag >> 1) & 1, diag & 1);

    if (!(ctrl & CORE_CTRL_ROM_LOADED)) {
        fprintf(stderr, "IDE: ERROR — rom_loaded is not set! ao486 cannot leave reset.\n"
                        "    Run the BIOS loader first so the BIOS/LPDDR path is live.\n");
        fclose(drv.fp);
        return 1;
    }

    if (wait_for_ao486_ready(base, "IDE", 1000) != 0) {
        fclose(drv.fp);
        return 1;
    }

    // Step 1: Configure IDE while system is running (CDC should be alive)
    printf("IDE: configuring drive...\n");
    mgmt_write_reg(base, IDE0_REG(6), 0x0099);   // drive 0+1 present (slave needed so BIOS status reads don't return 0xFF/BSY)
    mgmt_write_reg(base, IDE0_REG(0), 0x0001);   // blk_size = 256 words (1 sector)
    mgmt_write_reg(base, IDE0_REG(1), 0x0101);   // ATA signature: sector_count=1, sector=1
    mgmt_write_reg(base, IDE0_REG(2), 0x0000);   // cylinder=0 (0xFFFF = "no device"!)

    // Step 1b: Initialize CMOS with HDD type so BIOS knows a disk is present
    init_cmos_hdd(base, &drv, NULL);
    init_cmos_memory(base);

    // CDC smoke test: read reg 0 — returns {features[7:0], 6'd0, use_fast, io_done}
    // use_fast is hardcoded to 1 in system.v, so expect 0x0002 when features=0, io_done=0
    uint16_t rb = mgmt_read_reg(base, IDE0_REG(0));
    printf("IDE: CDC smoke test: reg0 readback=0x%04X (expect 0x0002) %s\n",
           rb, (rb == 0x0002) ? "OK" : ((rb == 0xFFFF) ? "FAIL-timeout" : "unexpected"));
    if (rb == 0xFFFF && do_reset) {
        fprintf(stderr, "IDE: CDC path not working (read timeout). Cannot proceed.\n");
        fclose(drv.fp);
        return 1;
    }
    if (rb == 0xFFFF && !do_reset) {
        printf("IDE: CDC not ready (ao486 may be in reset). Will configure on first reset request.\n");
    }

    uint32_t mgmt_st = *(volatile uint32_t *)(base + MGMT_STATUS_OFF);
    printf("IDE: MGMT_STATUS=0x%08X [wr_pend=%u rd_pend=%u fdd_req=%u ide0_req=%u ide1_req=%u]\n",
           mgmt_st, mgmt_st & 1, (mgmt_st >> 1) & 1,
           (mgmt_st >> 9) & 3, (mgmt_st >> 3) & 7, (mgmt_st >> 6) & 7);

    if (do_reset) {
        // Step 2: Reset ao486 so BIOS re-probes with drive present
        // present survives hw reset; blk_size does not — we re-set it after.
        printf("IDE: resetting ao486 for fresh BIOS boot...\n");
        ctrl = *core_ctrl_reg;  // re-read to be safe
        *core_ctrl_reg = ctrl | CORE_CTRL_RESET;
        usleep(100000);  // 100ms reset pulse
        *core_ctrl_reg = ctrl & ~CORE_CTRL_RESET;  // release (preserves rom_loaded)

        // Brief wait for reset sync chain (3 ao486_clk cycles = ~33ns, but give 50ms
        // for PLL re-lock and CDC to stabilize)
        usleep(50000);

        // Read diagnostics (non-blocking — just for info)
        diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);
        ctrl = *core_ctrl_reg;
        printf("IDE: post-reset CPU_DIAG=0x%03X [deassert=%u pll=%u rom=%u rst=%u]\n",
               diag, (diag >> 3) & 1, (diag >> 2) & 1, (diag >> 1) & 1, diag & 1);
        printf("IDE: post-reset CORE_CTRL=0x%08X [reset=%u rom_loaded=%u]\n",
               ctrl, ctrl & 1, (ctrl >> 1) & 1);

        if (!((diag >> 3) & 1)) {
            // ao486 still in reset — try a longer wait
            printf("IDE: ao486 not up yet, waiting up to 500ms...\n");
            for (int i = 0; i < 500; i++) {
                diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);
                if ((diag >> 3) & 1) {
                    printf("IDE: ao486 up after %dms (CPU_DIAG=0x%03X)\n", 50 + i, diag);
                    break;
                }
                usleep(1000);
            }
            if (!((diag >> 3) & 1)) {
                diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);
                ctrl = *core_ctrl_reg;
                printf("IDE: WARNING — ao486 still in reset after 550ms!\n");
                printf("IDE:   CPU_DIAG=0x%03X CORE_CTRL=0x%08X\n", diag, ctrl);
                printf("IDE:   Possible causes: PLL not locked, rom_loaded cleared,\n");
                printf("IDE:   or h2f_reset fired. Continuing anyway...\n");
            }
        } else {
            printf("IDE: ao486 up (within 50ms)\n");
        }

        if (wait_for_ao486_ready(base, "IDE", 1000) != 0) {
            fclose(drv.fp);
            return 1;
        }

        // Step 3: Re-set blk_size and ATA signature (hw reset cleared them)
        // present survives hw reset, so no need to re-write reg 6.
        mgmt_write_reg(base, IDE0_REG(0), 0x0001);   // blk_size = 256 words (1 sector)

        // Verify CDC still works after reset
        rb = mgmt_read_reg(base, IDE0_REG(0));
        printf("IDE: post-reset CDC check: readback=0x%04X %s\n",
               rb, (rb == 0xFFFF) ? "FAIL-timeout" : "OK");
        if (rb == 0xFFFF) {
            printf("IDE: WARNING — CDC may be dead after reset. Toggle state mismatch?\n");
            mgmt_st = *(volatile uint32_t *)(base + MGMT_STATUS_OFF);
            printf("IDE: MGMT_STATUS=0x%08X [wr_pend=%u rd_pend=%u]\n",
                   mgmt_st, mgmt_st & 1, (mgmt_st >> 1) & 1);
        }
    }

    // Check initial request
    uint32_t req = ide0_get_request(base);
    printf("IDE: initial ide0_req=%u (%s)\n", req, ide_request_name(req));

    // Install signal handler for clean exit
    struct sigaction sa;
    sa.sa_handler = ide_sigint_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, NULL);
    ide_running = 1;

    keyboard_open_devices();
    printf("IDE service running. Ctrl+C to stop.\n");

    uint32_t cmd_count = 0;
    uint32_t reset_count = 0;
    int idle_ticks = 0;          // counts 50µs ticks since last event
    int diag_printed = 0;        // only print idle diag once per event
    while (ide_running) {
        keyboard_pump_events(base);
        req = ide0_get_request(base);

        if (req == IDE_REQ_IDLE) {
            usleep(50);
            idle_ticks++;
            // After ~3 seconds of idle following a command, dump diagnostics
            if ((cmd_count > 0 || reset_count > 0) && !diag_printed
                && idle_ticks >= 60000) {  // 60000 * 50µs = 3s
                diag_printed = 1;
                // Read IDE registers via mgmt to see what the BIOS left behind
                uint16_t r0 = mgmt_read_reg(base, IDE0_REG(0));
                uint16_t r1 = mgmt_read_reg(base, IDE0_REG(1));
                uint16_t r2 = mgmt_read_reg(base, IDE0_REG(2));
                uint16_t r5 = mgmt_read_reg(base, IDE0_REG(5));
                uint32_t mgmt_st = *(volatile uint32_t *)(base + MGMT_STATUS_OFF);
                uint32_t bridge_st = *(volatile uint32_t *)(base + BRIDGE_STATE_OFF);
                (void)r0; (void)r1; (void)r2; (void)r5;
                (void)mgmt_st; (void)bridge_st;
            }
            continue;
        }

        idle_ticks = 0;
        diag_printed = 0;

        if (req == IDE_REQ_RESET) {
            reset_count++;

            // After hw core_reset, the CDC toggle state may be mismatched:
            // bridge-side wr_toggle != CDC done_toggle (forced to 0 by reset).
            // This makes wr_pending stuck at 1 until the CDC self-heals when
            // ao486 leaves reset. Wait for pending to clear before writing.
            uint32_t st = *(volatile uint32_t *)(base + MGMT_STATUS_OFF);
            if (st & 3) {
                (void)0;  // waiting for CDC pending to clear
                for (int i = 0; i < 2000; i++) {  // up to 2s
                    st = *(volatile uint32_t *)(base + MGMT_STATUS_OFF);
                    if ((st & 3) == 0)
                        break;
                    usleep(1000);
                }
                (void)0;  // continue regardless
            }

            // Configure drive registers. These survive sw_reset (only cleared
            // by ~rst_n for blk_size, and never cleared for present).
            mgmt_write_reg(base, IDE0_REG(6), 0x0099);   // drive 0+1 present (slave needed so BIOS status reads don't return 0xFF/BSY)
            mgmt_write_reg(base, IDE0_REG(0), 0x0001);   // blk_size = 256 words (1 sector)
            // ATA device signature after reset:
            //   sector_count=1, sector_num=1, cyl_low=0, cyl_high=0
            // ide.v resets cylinder to 0xFFFFFFFF which means "no device"!
            mgmt_write_reg(base, IDE0_REG(1), 0x0101);   // sector_count=1, sector=1
            mgmt_write_reg(base, IDE0_REG(2), 0x0000);   // cylinder_low=0, cylinder_high=0

            // Verify CDC is working (reg 0 read returns {features, 6'd0, use_fast, io_done})
            uint16_t rb = mgmt_read_reg(base, IDE0_REG(0));
            if (rb == 0xFFFF)
                printf("IDE: WARNING — CDC read timeout after config writes\n");

            // Check which drive the BIOS selected before SRST.
            // If slave is selected, set cylinder=0xFFFF so BIOS sees
            // ATA_TYPE_NONE (CL=FF, CH=FF) and skips IDENTIFY.
            {
                uint16_t r5 = mgmt_read_reg(base, IDE0_REG(5));
                uint8_t drv_sel = (r5 >> 4) & 1;
                if (drv_sel == 1) {
                    mgmt_write_reg(base, IDE0_REG(2), 0xFFFF);
                    mgmt_write_reg(base, IDE0_REG(4), 0xFFFF);
                    printf("IDE: RESET with slave selected — cyl=FFFF (NONE)\n");
                }
            }

            // Ack with retry: if BIOS SRST is still held, request=6 is continuously
            // driven and our ack gets overridden. Retry until it sticks.
            int ack_attempts = 0;
            for (int i = 0; i < 200; i++) {  // up to ~200ms
                mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY | IDE_ST_DSC);
                usleep(500);
                ack_attempts++;
                uint32_t post_req = ide0_get_request(base);
                if (post_req != IDE_REQ_RESET)
                    break;
                usleep(500);
            }
            (void)rb; (void)ack_attempts;
            continue;
        }

        if (req == IDE_REQ_NEW_CMD) {
            cmd_count++;
            handle_new_command(base, &drv, NULL);
            continue;
        }

        if (req == IDE_REQ_DATA_XFER) {
            handle_data_xfer(base);
            continue;
        }

        printf("IDE: unknown request %u\n", req);
        mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY);
    }

    printf("\nIDE service stopped after %u commands, %u resets.\n", cmd_count, reset_count);
    keyboard_close_devices();
    fclose(drv.fp);
    return 0;
}

static int floppy_service_loop(volatile uint8_t *base, const char *image_path,
                               int do_reset)
{
    struct floppy_drive drv;
    if (open_floppy_image(image_path, &drv) != 0)
        return 1;

    volatile uint32_t *core_ctrl_reg = (volatile uint32_t *)(base + CORE_CTRL_OFF);
    uint32_t ctrl = *core_ctrl_reg;
    uint32_t diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);

    printf("FDD: CORE_CTRL=0x%08X [reset=%u rom_loaded=%u]\n",
           ctrl, ctrl & 1, (ctrl >> 1) & 1);
    printf("FDD: CPU_DIAG=0x%03X [deassert=%u pll=%u rom=%u rst=%u]\n",
           diag, (diag >> 3) & 1, (diag >> 2) & 1, (diag >> 1) & 1, diag & 1);

    if (!(ctrl & CORE_CTRL_ROM_LOADED)) {
        fprintf(stderr, "FDD: ERROR — rom_loaded is not set! ao486 cannot leave reset.\n"
                        "    Run the BIOS loader first so the BIOS/LPDDR path is live.\n");
        fclose(drv.fp);
        return 1;
    }

    if (wait_for_ao486_ready(base, "FDD", 1000) != 0) {
        fclose(drv.fp);
        return 1;
    }

    printf("FDD: configuring drive...\n");
    configure_floppy_drive(base, &drv, 0);
    init_cmos_floppy(base, &drv, NULL);

    uint32_t mgmt_st = *(volatile uint32_t *)(base + MGMT_STATUS_OFF);
    printf("FDD: MGMT_STATUS=0x%08X [wr_pend=%u rd_pend=%u fdd_req=%u ide0_req=%u ide1_req=%u]\n",
           mgmt_st, mgmt_st & 1, (mgmt_st >> 1) & 1,
           (mgmt_st >> 9) & 3, (mgmt_st >> 3) & 7, (mgmt_st >> 6) & 7);

    if (do_reset) {
        printf("FDD: resetting ao486 for fresh BIOS boot...\n");
        *core_ctrl_reg = ctrl | CORE_CTRL_RESET;
        usleep(100000);
        *core_ctrl_reg = ctrl & ~CORE_CTRL_RESET;
        usleep(50000);

        diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);
        ctrl = *core_ctrl_reg;
        printf("FDD: post-reset CPU_DIAG=0x%03X [deassert=%u pll=%u rom=%u rst=%u]\n",
               diag, (diag >> 3) & 1, (diag >> 2) & 1, (diag >> 1) & 1, diag & 1);
        printf("FDD: post-reset CORE_CTRL=0x%08X [reset=%u rom_loaded=%u]\n",
               ctrl, ctrl & 1, (ctrl >> 1) & 1);

        if (wait_for_ao486_ready(base, "FDD", 1000) != 0) {
            fclose(drv.fp);
            return 1;
        }

        configure_floppy_drive(base, &drv, 0);
        init_cmos_floppy(base, &drv, NULL);
    }

    uint32_t req = fdd0_get_request(base);
    printf("FDD: initial fdd0_req=%u (%s)\n", req, fdd_request_name(req));
    struct floppy_log_state log_state = {0};

    struct sigaction sa;
    sa.sa_handler = ide_sigint_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, NULL);
    ide_running = 1;

    keyboard_open_devices();
    printf("FDD service running. Ctrl+C to stop.\n");

    uint32_t read_count = 0;
    uint32_t write_count = 0;
    while (ide_running) {
        keyboard_pump_events(base);
        req = fdd0_get_request(base);
        if (req == 0) {
            usleep(50);
            continue;
        }

        if (req == 1)
            read_count++;
        else if (req == 2)
            write_count++;

        if (handle_floppy_request(base, &drv, NULL, &log_state) != 0) {
            floppy_log_flush(&log_state);
            keyboard_close_devices();
            fclose(drv.fp);
            return 1;
        }
    }

    floppy_log_flush(&log_state);
    printf("\nFDD service stopped after %u reads, %u writes.\n", read_count, write_count);
    keyboard_close_devices();
    fclose(drv.fp);
    return 0;
}

// ============================================================================
// OSD Menu System
// ============================================================================

// OSD tile RAM helpers (adapted from input_common.h)
static volatile uint32_t *g_osd_tile32;
static uint32_t g_osd_shadow[1024];  // shadow buffer (HPS tile reads return 0)
static int g_osd_cols, g_osd_rows;

static void osd_setup(volatile uint8_t *base, int cols, int rows,
                       int x_chars, int y_chars, int scale,
                       int first_row, int last_row,
                       uint8_t highlight_attr, uint8_t normal_attr)
{
    g_osd_tile32 = (volatile uint32_t *)(base + OSD_TILE_OFF);
    g_osd_cols = cols;
    g_osd_rows = rows;

    volatile uint32_t *cfg0 = (volatile uint32_t *)(base + OSD_CFG0_OFF);
    volatile uint32_t *cfg1 = (volatile uint32_t *)(base + OSD_CFG1_OFF);

    // CFG0: [31:24]=y_chars, [23:16]=x_chars, [12:8]=rows, [7:6]=scale_enc, [5:0]=cols
    *cfg0 = ((uint32_t)(y_chars & 0xFF) << 24) |
            ((uint32_t)(x_chars & 0xFF) << 16) |
            ((uint32_t)(rows & 0x1F) << 8) |
            ((uint32_t)(OSD_SCALE_ENC(scale) & 0x3) << 6) |
            (cols & 0x3F);
    *cfg1 = ((uint32_t)(normal_attr) << 24) |
            ((uint32_t)(highlight_attr) << 16) |
            ((uint32_t)(last_row & 0x1F) << 8) |
            (first_row & 0x1F);
}

static void osd_enable(volatile uint8_t *base, int enable)
{
    volatile uint32_t *ctrl = (volatile uint32_t *)(base + OSD_CTRL_OFF);
    *ctrl = enable ? (OSD_CTRL_ENABLE | OSD_CTRL_INPUT_LOCK) : 0;
}

static void osd_putchar(int row, int col, int ch, uint8_t fg, uint8_t bg, int transp)
{
    if (row < 0 || row >= g_osd_rows || col < 0 || col >= g_osd_cols)
        return;
    int cell_idx = row * 64 + col;
    int word_idx = cell_idx >> 1;
    uint32_t val = g_osd_shadow[word_idx];
    uint16_t cell = CELL(ch, fg, bg, transp);
    if (cell_idx & 1)
        val = (val & 0x0000FFFF) | ((uint32_t)cell << 16);
    else
        val = (val & 0xFFFF0000) | cell;
    g_osd_shadow[word_idx] = val;
    g_osd_tile32[word_idx] = val;
}

static void osd_clear(uint8_t fg, uint8_t bg, int transp)
{
    uint16_t cell = CELL(' ', fg, bg, transp);
    uint32_t pair = ((uint32_t)cell << 16) | cell;
    for (int i = 0; i < 1024; i++) {
        g_osd_shadow[i] = pair;
        g_osd_tile32[i] = pair;
    }
}

static void osd_puts(int row, int col, const char *str, uint8_t fg, uint8_t bg, int transp)
{
    while (*str && col < g_osd_cols) {
        osd_putchar(row, col, *str, fg, bg, transp);
        str++;
        col++;
    }
}

static void osd_box(int r1, int c1, int r2, int c2, uint8_t fg, uint8_t bg)
{
    osd_putchar(r1, c1, DBOX_TL, fg, bg, 0);
    osd_putchar(r1, c2, DBOX_TR, fg, bg, 0);
    osd_putchar(r2, c1, DBOX_BL, fg, bg, 0);
    osd_putchar(r2, c2, DBOX_BR, fg, bg, 0);
    for (int c = c1 + 1; c < c2; c++) {
        osd_putchar(r1, c, DBOX_H, fg, bg, 0);
        osd_putchar(r2, c, DBOX_H, fg, bg, 0);
    }
    for (int r = r1 + 1; r < r2; r++) {
        osd_putchar(r, c1, DBOX_V, fg, bg, 0);
        osd_putchar(r, c2, DBOX_V, fg, bg, 0);
    }
}

static void osd_hline(int row, int c1, int c2, uint8_t fg, uint8_t bg)
{
    osd_putchar(row, c1, DBOX_LT, fg, bg, 0);
    osd_putchar(row, c2, DBOX_RT, fg, bg, 0);
    for (int c = c1 + 1; c < c2; c++)
        osd_putchar(row, c, DBOX_H, fg, bg, 0);
}

// ---- OSD menu state ----

enum {
    MENU_REBOOT = 0,
    MENU_FLOPPY_A,
    MENU_FLOPPY_B,
    MENU_IDE_HDD0,
    MENU_IDE_HDD1,
    MENU_CDROM,
    MENU_BOOT_ORDER,
    MENU_CPU_SPEED,
    MENU_VIDEO_OUTPUT,
    MENU_DATETIME,
    MENU_SAVE_CONFIG
};

enum {
    OSD_STATE_MAIN = 0,
    OSD_STATE_FILE_BROWSER,
    OSD_STATE_VIDEO_SELECT,
    OSD_STATE_VIDEO_CONFIRM
};

#define MAX_FILES        128
#define MAX_FNAME_LEN    256
#define BROWSER_VISIBLE  8

static struct {
    volatile uint8_t *base;
    int state;
    int browser_target;       // MENU_FLOPPY_A, etc.
    int boot_order;           // index into boot_combos[]
    int cpu_speed;            // index into cpu_speed_options[]
    int video_output;         // index into video_output_options[]

    // Current image paths
    char floppy_a_path[512];
    char floppy_b_path[512];
    char ide0_path[512];
    char ide1_path[512];
    char cdrom_path[512];
    char floppy_dir[512];     // derived from floppy image path

    // File browser
    char browse_dir[512];     // current directory being browsed
    char files[MAX_FILES][MAX_FNAME_LEN];
    int  file_is_dir[MAX_FILES];
    int  file_count;
    int  file_scroll;
} g_osd;

// CPU speed options
#define NUM_CPU_SPEEDS 4
static const struct { int index; const char *label; } cpu_speed_options[] = {
    { 0, "Turbo (90 MHz)" },
    { 1, "Slow (15 MHz)"  },
    { 2, "Medium (30 MHz)" },
    { 3, "Fast (56 MHz)"  }
};

// Video output mode options (index matches RTL output_mode encoding)
#define NUM_VIDEO_MODES 2  // only 720p and 1080p until Phase 7 hardware validation
static const struct { int index; const char *label; } video_output_options[] = {
    { 0, "720p"      },
    { 1, "1080p"     },
    // { 2, "1600x1200" },  // Phase 7: uncomment after hardware validation
    // { 3, "1920x1440" },  // Phase 8: experimental
};

// Boot order options: {first, second}
static const struct { unsigned first; unsigned second; const char *label; } boot_combos[] = {
    { 2, 1, "HDD, Floppy"    },
    { 1, 2, "Floppy, HDD"    },
    { 2, 0, "HDD only"       },
    { 1, 0, "Floppy only"    },
    { 3, 2, "CDROM, HDD"     },
};
#define NUM_BOOT_COMBOS (int)(sizeof(boot_combos) / sizeof(boot_combos[0]))

static const char *basename_ptr(const char *path)
{
    const char *p = strrchr(path, '/');
    return p ? p + 1 : path;
}

static void osd_draw_menu_item(int row, int col, const char *label, const char *value,
                                uint8_t label_fg, uint8_t bg, int width)
{
    // Fill row interior with spaces
    for (int c = col; c < col + width; c++)
        osd_putchar(row, c, ' ', label_fg, bg, 0);

    // Label: left-aligned with 2-char indent inside border
    osd_puts(row, col + 2, label, label_fg, bg, 0);

    if (value && value[0]) {
        // Value: aligned to fixed column (OSD_LABEL_WIDTH + 3 from border)
        int val_col = col + 2 + OSD_LABEL_WIDTH;
        int avail = width - 2 - OSD_LABEL_WIDTH - 1;  // right margin
        if (avail > 0) {
            int vlen = (int)strlen(value);
            uint8_t val_fg = CGA_LCYAN;
            // De-emphasize "(none)" entries
            if (strcmp(value, "(none)") == 0)
                val_fg = CGA_DGRAY;
            if (vlen > avail) {
                char trunc[64];
                snprintf(trunc, sizeof(trunc), "..%s", value + vlen - (avail - 2));
                osd_puts(row, val_col, trunc, val_fg, bg, 0);
            } else {
                osd_puts(row, val_col, value, val_fg, bg, 0);
            }
        }
    }
}

static void osd_draw_main_menu(void)
{
    uint8_t fg = CGA_WHITE, bg = CGA_BLUE;
    uint8_t border_fg = CGA_LGRAY;
    uint8_t action_fg = CGA_YELLOW;
    int w = g_osd_cols - 2;  // interior width (minus borders)

    osd_clear(fg, bg, 0);
    osd_box(0, 0, g_osd_rows - 1, g_osd_cols - 1, border_fg, bg);
    osd_hline(2, 0, g_osd_cols - 1, border_fg, bg);

    // Title — centered
    {
        const char *title = "ao486 Configuration";
        int tlen = (int)strlen(title);
        int tcol = (g_osd_cols - tlen) / 2;
        if (tcol < 2) tcol = 2;
        osd_puts(1, tcol, title, CGA_YELLOW, bg, 0);
    }

    // Menu items (contiguous rows OSD_FIRST_ROW through OSD_LAST_ROW)
    // Action item
    osd_draw_menu_item(3,  1, "Reboot", NULL, action_fg, bg, w);

    // Storage group
    osd_draw_menu_item(4,  1, "Floppy A:", g_osd.floppy_a_path[0] ? basename_ptr(g_osd.floppy_a_path) : "(none)", fg, bg, w);
    osd_draw_menu_item(5,  1, "Floppy B:", g_osd.floppy_b_path[0] ? basename_ptr(g_osd.floppy_b_path) : "(none)", fg, bg, w);
    osd_draw_menu_item(6,  1, "IDE HDD 0:", g_osd.ide0_path[0] ? basename_ptr(g_osd.ide0_path) : "(none)", fg, bg, w);
    osd_draw_menu_item(7,  1, "IDE HDD 1:", g_osd.ide1_path[0] ? basename_ptr(g_osd.ide1_path) : "(none)", fg, bg, w);
    osd_draw_menu_item(8,  1, "CD-ROM:", g_osd.cdrom_path[0] ? basename_ptr(g_osd.cdrom_path) : "(none)", fg, bg, w);

    // Settings group
    osd_draw_menu_item(9,  1, "Boot Order:", boot_combos[g_osd.boot_order].label, fg, bg, w);
    osd_draw_menu_item(10, 1, "CPU Speed:", cpu_speed_options[g_osd.cpu_speed].label, fg, bg, w);
    osd_draw_menu_item(11, 1, "Video:", video_output_options[g_osd.video_output].label, fg, bg, w);

    // Date/Time
    {
        time_t t = time(NULL);
        struct tm *tm = localtime(&t);
        char dtbuf[32];
        snprintf(dtbuf, sizeof(dtbuf), "%04d-%02d-%02d %02d:%02d",
                 tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday,
                 tm->tm_hour, tm->tm_min);
        osd_draw_menu_item(12, 1, "Date/Time:", dtbuf, fg, bg, w);
    }

    // Action item
    osd_draw_menu_item(13, 1, "Save Config", NULL, action_fg, bg, w);
}

// ---- File browser ----

static int file_ext_match(const char *name, const char *ext)
{
    int nlen = (int)strlen(name);
    int elen = (int)strlen(ext);
    if (nlen < elen) return 0;
    return strcasecmp(name + nlen - elen, ext) == 0;
}

static int scan_directory(const char *dir_path, const char **exts, int num_exts)
{
    DIR *d = opendir(dir_path);
    if (!d) {
        printf("OSD: cannot open '%s'\n", dir_path);
        return 0;
    }

    // Resolve to canonical path
    char resolved[512];
    if (realpath(dir_path, resolved))
        snprintf(g_osd.browse_dir, sizeof(g_osd.browse_dir), "%s", resolved);
    else
        snprintf(g_osd.browse_dir, sizeof(g_osd.browse_dir), "%s", dir_path);

    g_osd.file_count = 0;

    // Add ".." entry unless at filesystem root
    if (strcmp(g_osd.browse_dir, "/") != 0) {
        snprintf(g_osd.files[0], MAX_FNAME_LEN, "..");
        g_osd.file_is_dir[0] = 1;
        g_osd.file_count = 1;
    }

    // Add "<none>" entry to allow ejecting the current image
    snprintf(g_osd.files[g_osd.file_count], MAX_FNAME_LEN, "<none>");
    g_osd.file_is_dir[g_osd.file_count] = 0;
    g_osd.file_count++;

    // Collect directories and matching files separately, then merge
    int dir_count = 0;
    char dirs[MAX_FILES][MAX_FNAME_LEN];
    int file_count = 0;
    char files[MAX_FILES][MAX_FNAME_LEN];

    struct dirent *ent;
    while ((ent = readdir(d)) != NULL) {
        if (ent->d_name[0] == '.') continue;

        if (ent->d_type == DT_DIR) {
            if (dir_count < MAX_FILES)
                snprintf(dirs[dir_count++], MAX_FNAME_LEN, "%s", ent->d_name);
        } else {
            int match = 0;
            for (int i = 0; i < num_exts; i++) {
                if (file_ext_match(ent->d_name, exts[i])) { match = 1; break; }
            }
            if (match && file_count < MAX_FILES)
                snprintf(files[file_count++], MAX_FNAME_LEN, "%s", ent->d_name);
        }
    }
    closedir(d);

    // Sort directories and files separately
    for (int i = 0; i < dir_count - 1; i++)
        for (int j = i + 1; j < dir_count; j++)
            if (strcasecmp(dirs[i], dirs[j]) > 0) {
                char tmp[MAX_FNAME_LEN];
                memcpy(tmp, dirs[i], MAX_FNAME_LEN);
                memcpy(dirs[i], dirs[j], MAX_FNAME_LEN);
                memcpy(dirs[j], tmp, MAX_FNAME_LEN);
            }
    for (int i = 0; i < file_count - 1; i++)
        for (int j = i + 1; j < file_count; j++)
            if (strcasecmp(files[i], files[j]) > 0) {
                char tmp[MAX_FNAME_LEN];
                memcpy(tmp, files[i], MAX_FNAME_LEN);
                memcpy(files[i], files[j], MAX_FNAME_LEN);
                memcpy(files[j], tmp, MAX_FNAME_LEN);
            }

    // Append directories first, then files
    for (int i = 0; i < dir_count && g_osd.file_count < MAX_FILES; i++) {
        snprintf(g_osd.files[g_osd.file_count], MAX_FNAME_LEN, "%s", dirs[i]);
        g_osd.file_is_dir[g_osd.file_count] = 1;
        g_osd.file_count++;
    }
    for (int i = 0; i < file_count && g_osd.file_count < MAX_FILES; i++) {
        snprintf(g_osd.files[g_osd.file_count], MAX_FNAME_LEN, "%s", files[i]);
        g_osd.file_is_dir[g_osd.file_count] = 0;
        g_osd.file_count++;
    }

    printf("OSD: '%s' — %d dirs, %d files\n", g_osd.browse_dir, dir_count, file_count);
    return g_osd.file_count;
}

static void osd_draw_file_browser(void)
{
    uint8_t fg = CGA_LGRAY, bg = CGA_BLUE;
    int w = g_osd_cols - 2;

    osd_clear(fg, bg, 0);
    osd_box(0, 0, g_osd_rows - 1, g_osd_cols - 1, CGA_WHITE, bg);
    osd_hline(2, 0, g_osd_cols - 1, CGA_WHITE, bg);

    // Title
    const char *title = "Select Image";
    if (g_osd.browser_target == MENU_FLOPPY_A) title = "Select Floppy A";
    else if (g_osd.browser_target == MENU_FLOPPY_B) title = "Select Floppy B";
    else if (g_osd.browser_target == MENU_IDE_HDD0) title = "Select IDE HDD 0";
    else if (g_osd.browser_target == MENU_IDE_HDD1) title = "Select IDE HDD 1";
    osd_puts(1, 2, title, CGA_YELLOW, bg, 0);

    // Show current path (truncated) on row 1 right side
    {
        int maxw = g_osd_cols - 4 - (int)strlen(title);
        if (maxw > 4) {
            const char *dir = g_osd.browse_dir;
            int dlen = (int)strlen(dir);
            if (dlen > maxw) dir = dir + dlen - maxw;
            osd_puts(1, g_osd_cols - 2 - (int)strlen(dir), dir, CGA_LGRAY, bg, 0);
        }
    }

    // File list (rows 3-10 = 8 visible items)
    int visible = BROWSER_VISIBLE;
    if (g_osd.file_count == 0) {
        osd_puts(3, 2, "(empty directory)", CGA_LRED, bg, 0);
        return;
    }

    for (int i = 0; i < visible && (i + g_osd.file_scroll) < g_osd.file_count; i++) {
        int fi = i + g_osd.file_scroll;
        char display[64];
        if (g_osd.file_is_dir[fi])
            snprintf(display, sizeof(display), "[%.*s]", w - 4, g_osd.files[fi]);
        else
            snprintf(display, sizeof(display), "%.*s", w - 2, g_osd.files[fi]);
        for (int c = 1; c < g_osd_cols - 1; c++)
            osd_putchar(3 + i, c, ' ', fg, bg, 0);
        uint8_t entry_fg = g_osd.file_is_dir[fi] ? CGA_YELLOW :
                           (strcmp(g_osd.files[fi], "<none>") == 0) ? CGA_LRED : fg;
        osd_puts(3 + i, 2, display, entry_fg, bg, 0);
    }

    // Scroll indicators
    if (g_osd.file_scroll > 0)
        osd_putchar(3, g_osd_cols - 2, 0x18, CGA_YELLOW, bg, 0);  // up arrow
    if (g_osd.file_scroll + visible < g_osd.file_count)
        osd_putchar(10, g_osd_cols - 2, 0x19, CGA_YELLOW, bg, 0); // down arrow
}

// ---- Image swap functions ----

static int swap_floppy_image(struct floppy_drive *fdd, volatile uint8_t *base,
                              const char *new_path, int drive_idx,
                              const struct floppy_drive *other_drv)
{
    int is_read_only = 0;
    FILE *new_fp = fopen(new_path, "r+b");
    if (!new_fp) {
        new_fp = fopen(new_path, "rb");
        if (!new_fp) {
            fprintf(stderr, "OSD: cannot open '%s': %s\n", new_path, strerror(errno));
            return -1;
        }
        is_read_only = 1;
    }

    fseek(new_fp, 0, SEEK_END);
    long fsize = ftell(new_fp);
    fseek(new_fp, 0, SEEK_SET);

    if (fsize <= 0 || (fsize & 511) != 0) {
        fprintf(stderr, "OSD: invalid floppy image size %ld\n", fsize);
        fclose(new_fp);
        return -1;
    }

    // Detect geometry from size — reject unsupported sizes (must match open_floppy_image)
    int geo_ok = 1;
    uint32_t cyls = 0, heads = 0, spt = 0;
    uint8_t cmos_type = 0;
    switch (fsize) {
        case 163840:  cyls=40; heads=1; spt=8;  cmos_type=6; break;
        case 184320:  cyls=40; heads=1; spt=9;  cmos_type=7; break;
        case 327680:  cyls=40; heads=2; spt=8;  cmos_type=8; break;
        case 368640:  cyls=40; heads=2; spt=9;  cmos_type=1; break;
        case 737280:  cyls=80; heads=2; spt=9;  cmos_type=3; break;
        case 1228800: cyls=80; heads=2; spt=15; cmos_type=2; break;
        case 1474560: cyls=80; heads=2; spt=18; cmos_type=4; break;
        case 2949120: cyls=80; heads=2; spt=36; cmos_type=5; break;
        default:      geo_ok = 0; break;
    }

    if (!geo_ok) {
        fprintf(stderr, "OSD: unsupported floppy image size %ld for '%s'\n", fsize, new_path);
        fclose(new_fp);
        return -1;
    }

    // Close old image and swap in new one
    if (fdd->fp) fclose(fdd->fp);
    fdd->fp = new_fp;
    fdd->total_sectors = (uint32_t)(fsize / 512);
    fdd->read_only = is_read_only;
    fdd->cylinders = cyls;
    fdd->heads = heads;
    fdd->spt = spt;
    fdd->cmos_type = cmos_type;

    // Reconfigure hardware
    configure_floppy_drive(base, fdd, drive_idx);
    if (drive_idx == 0)
        init_cmos_floppy(base, fdd, other_drv);
    else
        init_cmos_floppy(base, other_drv, fdd);

    printf("OSD: floppy %c swapped to '%s' (%u sectors, C=%u H=%u S=%u)\n",
           'A' + drive_idx, new_path, fdd->total_sectors, fdd->cylinders, fdd->heads, fdd->spt);
    return 0;
}

static void osd_apply_boot_order(volatile uint8_t *base)
{
    volatile uint32_t *cfg0 = (volatile uint32_t *)(base + CFG0_OFF);
    uint32_t c = *cfg0;
    c &= ~((3u << CFG0_BOOT_SHIFT) | (3u << CFG0_FLOPPY_SHIFT));
    c |= (boot_combos[g_osd.boot_order].first << CFG0_FLOPPY_SHIFT) |
         (boot_combos[g_osd.boot_order].second << CFG0_BOOT_SHIFT);
    *cfg0 = c;
    (void)0;  // boot order applied silently
}

static void osd_set_rtc_from_system(volatile uint8_t *base)
{
    time_t t = time(NULL);
    struct tm *tm = localtime(&t);

    // BCD encode
    #define BCD(v) (uint8_t)((((v) / 10) << 4) | ((v) % 10))
    mgmt_write_reg(base, RTC_REG(0x00), BCD(tm->tm_sec));
    mgmt_write_reg(base, RTC_REG(0x02), BCD(tm->tm_min));
    mgmt_write_reg(base, RTC_REG(0x04), BCD(tm->tm_hour));
    mgmt_write_reg(base, RTC_REG(0x06), BCD(tm->tm_wday + 1));
    mgmt_write_reg(base, RTC_REG(0x07), BCD(tm->tm_mday));
    mgmt_write_reg(base, RTC_REG(0x08), BCD(tm->tm_mon + 1));
    mgmt_write_reg(base, RTC_REG(0x09), BCD(tm->tm_year % 100));
    mgmt_write_reg(base, RTC_REG(0x32), BCD(tm->tm_year / 100 + 19));  // century
    // Status register B: 24h mode, no alarm, BCD
    mgmt_write_reg(base, RTC_REG(0x0B), 0x02);
    #undef BCD
    (void)tm;  // RTC synced silently
}

// Forward declarations for CD-ROM handlers (defined after open_ide_image)
static void cdrom_init_secondary(volatile uint8_t *base, struct cdrom_drive *cd);
static void handle_secondary_reset(volatile uint8_t *base);

static void reconfigure_ide_and_floppy_after_reset(volatile uint8_t *base,
                                                   const struct ide_drive *ide_drv,
                                                   const struct ide_drive *ide_drv1,
                                                   const struct floppy_drive *fdd_a,
                                                   const struct floppy_drive *fdd_b,
                                                   int update_rtc_and_boot)
{
    wait_for_mgmt_idle(base, 2000);

    int have_any_ide = (ide_drv && ide_drv->fp) || (ide_drv1 && ide_drv1->fp);
    if (have_any_ide) {
        mgmt_write_reg(base, IDE0_REG(6), 0x0099);   // both present always
        mgmt_write_reg(base, IDE0_REG(0), 0x0001);
        mgmt_write_reg(base, IDE0_REG(1), 0x0101);
        mgmt_write_reg(base, IDE0_REG(2), 0x0000);
        init_cmos_hdd(base, ide_drv, ide_drv1);
    } else {
        mgmt_write_reg(base, IDE0_REG(6), 0x0088);   // no IDE drives present
    }
    init_cmos_memory(base);
    if (fdd_a && fdd_a->fp)
        configure_floppy_drive(base, fdd_a, 0);
    else
        mgmt_write_reg(base, FDD0_REG(0), 0);  // clear stale media_present
    if (fdd_b && fdd_b->fp)
        configure_floppy_drive(base, fdd_b, 1);
    else
        mgmt_write_reg(base, FDD1_REG(0), 0);  // clear stale media_present
    init_cmos_floppy(base, fdd_a, fdd_b);

    // Re-initialize secondary channel (CD-ROM) after reset
    cdrom_init_secondary(base, &cdrom_drv);

    if (update_rtc_and_boot) {
        osd_set_rtc_from_system(base);
        osd_apply_boot_order(base);
    }

    // Ack the hw-reset-generated RESET.  Use short (10µs) poll intervals
    // so we don't accidentally consume BIOS-initiated SRSTs that should be
    // handled by the main poll loop.  The CDC round-trip is ~1µs, so 10µs
    // gives plenty of margin.  The old 500µs delay was long enough for the
    // BIOS to issue its own SRST, which we'd then consume — stealing a
    // reset+IDENTIFY cycle from the poll loop and causing boot failure.
    if (ide0_get_request(base) == IDE_REQ_RESET) {
        for (int i = 0; i < 2000; i++) {  // up to 20ms
            mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY | IDE_ST_DSC);
            usleep(10);
            if (ide0_get_request(base) != IDE_REQ_RESET)
                break;
            usleep(10);
        }
    }

    // Secondary channel (CD-ROM): ack reset with ATAPI signature if present
    if (ide1_get_request(base) == IDE_REQ_RESET) {
        for (int i = 0; i < 2000; i++) {
            handle_secondary_reset(base);
            usleep(10);
            if (ide1_get_request(base) != IDE_REQ_RESET)
                break;
            usleep(10);
        }
    }
}

// ---- Config save/load ----

#define CONFIG_FILE "/home/terasic/ao486.cfg"

static void osd_save_config(void)
{
    FILE *fp = fopen(CONFIG_FILE, "w");
    if (!fp) {
        fprintf(stderr, "OSD: cannot save config to %s: %s\n", CONFIG_FILE, strerror(errno));
        return;
    }
    fprintf(fp, "floppy_a=%s\n", g_osd.floppy_a_path);
    fprintf(fp, "floppy_b=%s\n", g_osd.floppy_b_path);
    fprintf(fp, "ide0=%s\n", g_osd.ide0_path);
    fprintf(fp, "ide1=%s\n", g_osd.ide1_path);
    fprintf(fp, "cdrom=%s\n", g_osd.cdrom_path);
    fprintf(fp, "boot_order=%d\n", g_osd.boot_order);
    fprintf(fp, "cpu_speed=%d\n", g_osd.cpu_speed);
    fprintf(fp, "video_output=%d\n", g_osd.video_output);
    fclose(fp);
    printf("OSD: config saved to %s\n", CONFIG_FILE);
}

static void osd_load_config(void)
{
    FILE *fp = fopen(CONFIG_FILE, "r");
    if (!fp) return;

    char line[1024];
    while (fgets(line, sizeof(line), fp)) {
        // Remove newline
        char *nl = strchr(line, '\n');
        if (nl) *nl = '\0';

        char *eq = strchr(line, '=');
        if (!eq) continue;
        *eq = '\0';
        char *val = eq + 1;

        if (strcmp(line, "floppy_a") == 0) snprintf(g_osd.floppy_a_path, sizeof(g_osd.floppy_a_path), "%s", val);
        else if (strcmp(line, "floppy_b") == 0) snprintf(g_osd.floppy_b_path, sizeof(g_osd.floppy_b_path), "%s", val);
        else if (strcmp(line, "ide0") == 0) snprintf(g_osd.ide0_path, sizeof(g_osd.ide0_path), "%s", val);
        else if (strcmp(line, "ide1") == 0) snprintf(g_osd.ide1_path, sizeof(g_osd.ide1_path), "%s", val);
        else if (strcmp(line, "cdrom") == 0) snprintf(g_osd.cdrom_path, sizeof(g_osd.cdrom_path), "%s", val);
        else if (strcmp(line, "boot_order") == 0) g_osd.boot_order = atoi(val) % NUM_BOOT_COMBOS;
        else if (strcmp(line, "cpu_speed") == 0) g_osd.cpu_speed = atoi(val) % NUM_CPU_SPEEDS;
        else if (strcmp(line, "video_output") == 0) g_osd.video_output = atoi(val) % NUM_VIDEO_MODES;
    }
    fclose(fp);
    printf("OSD: config loaded from %s\n", CONFIG_FILE);
}

// ---- OSD init and action handling ----

static void osd_init(volatile uint8_t *base)
{
    g_osd.base = base;
    g_osd.state = OSD_STATE_MAIN;

    // Read current CPU speed from hardware so menu reflects reality
    {
        uint32_t reg = *(volatile uint32_t *)(base + CPU_SPEED_OFF);
        int ack = (reg >> 4) & 0x7;
        if (ack < NUM_CPU_SPEEDS)
            g_osd.cpu_speed = ack;
    }

    // Init video output from bridge register (default 1 = 1080p)
    {
        uint32_t reg = *(volatile uint32_t *)(base + VIDEO_MODE_OFF);
        int mode = reg & 0x3;
        if (mode < NUM_VIDEO_MODES)
            g_osd.video_output = mode;
        else
            g_osd.video_output = 1;  // fallback to 1080p
    }

    // Compute OSD dimensions based on active video mode
    {
        int cols, rows, x_chars, y_chars, scale;
        osd_get_dimensions(g_osd.video_output, &cols, &rows, &x_chars, &y_chars, &scale);
        osd_setup(base, cols, rows, x_chars, y_chars, scale,
                  OSD_FIRST_ROW, OSD_LAST_ROW,
                  ATTR(CGA_WHITE, CGA_CYAN, 0),    // highlight: white on cyan
                  ATTR(CGA_WHITE, CGA_BLUE, 0));    // normal: white on blue
    }

    osd_enable(base, 1);
    osd_draw_main_menu();
}

static void osd_enter_file_browser(int target_item, const char *search_dir)
{
    g_osd.state = OSD_STATE_FILE_BROWSER;
    g_osd.browser_target = target_item;
    g_osd.file_scroll = 0;

    const char *floppy_exts[] = { ".img", ".ima" };
    const char *hdd_exts[] = { ".img", ".hdd", ".vhd" };
    const char *cdrom_exts[] = { ".iso", ".img" };
    const char **exts;
    int num_exts;

    if (target_item == MENU_FLOPPY_A || target_item == MENU_FLOPPY_B) {
        exts = floppy_exts;
        num_exts = 2;
    } else if (target_item == MENU_CDROM) {
        exts = cdrom_exts;
        num_exts = 2;
    } else {
        exts = hdd_exts;
        num_exts = 3;
    }

    scan_directory(search_dir, exts, num_exts);

    // Adjust FSM selectable range for file list
    int last = OSD_FIRST_ROW + (g_osd.file_count < BROWSER_VISIBLE ? g_osd.file_count : BROWSER_VISIBLE) - 1;
    if (last < OSD_FIRST_ROW) last = OSD_FIRST_ROW;

    volatile uint32_t *cfg1 = (volatile uint32_t *)(g_osd.base + OSD_CFG1_OFF);
    *cfg1 = (ATTR(CGA_LGRAY, CGA_BLUE, 0) << 24) |
            (ATTR(CGA_WHITE, CGA_CYAN, 0) << 16) |
            ((uint32_t)(last & 0x1F) << 8) |
            (OSD_FIRST_ROW & 0x1F);

    osd_draw_file_browser();
}

static void osd_return_to_main(void)
{
    g_osd.state = OSD_STATE_MAIN;

    // Restore FSM selectable range and colors
    volatile uint32_t *cfg1 = (volatile uint32_t *)(g_osd.base + OSD_CFG1_OFF);
    *cfg1 = (ATTR(CGA_WHITE, CGA_BLUE, 0) << 24) |
            (ATTR(CGA_WHITE, CGA_CYAN, 0) << 16) |
            ((uint32_t)(OSD_LAST_ROW & 0x1F) << 8) |
            (OSD_FIRST_ROW & 0x1F);

    osd_draw_main_menu();
}

// ---- Video resolution submenu ----

static int g_video_pending;  // pending video mode selection (index into video_output_options)

static void osd_draw_video_select(void)
{
    uint8_t fg = CGA_WHITE, bg = CGA_BLUE;
    uint8_t border_fg = CGA_LGRAY;

    osd_clear(fg, bg, 0);
    osd_box(0, 0, g_osd_rows - 1, g_osd_cols - 1, border_fg, bg);
    osd_hline(2, 0, g_osd_cols - 1, border_fg, bg);

    {
        const char *title = "Video Output";
        int tlen = (int)strlen(title);
        int tcol = (g_osd_cols - tlen) / 2;
        if (tcol < 2) tcol = 2;
        osd_puts(1, tcol, title, CGA_YELLOW, bg, 0);
    }

    // List modes starting at OSD_FIRST_ROW
    for (int i = 0; i < NUM_VIDEO_MODES; i++) {
        int row = OSD_FIRST_ROW + i;
        // Clear row interior
        for (int c = 1; c < g_osd_cols - 1; c++)
            osd_putchar(row, c, ' ', fg, bg, 0);

        // Current mode indicator
        if (i == g_osd.video_output)
            osd_putchar(row, 2, 0x10, CGA_LGREEN, bg, 0);  // ► marker

        osd_puts(row, 4, video_output_options[i].label, fg, bg, 0);

        if (i == g_osd.video_output)
            osd_puts(row, 4 + (int)strlen(video_output_options[i].label) + 1,
                     "(current)", CGA_DGRAY, bg, 0);
    }
}

static void osd_enter_video_select(void)
{
    g_osd.state = OSD_STATE_VIDEO_SELECT;

    // Set FSM selectable range to the mode list
    int last = OSD_FIRST_ROW + NUM_VIDEO_MODES - 1;
    volatile uint32_t *cfg1 = (volatile uint32_t *)(g_osd.base + OSD_CFG1_OFF);
    *cfg1 = (ATTR(CGA_WHITE, CGA_BLUE, 0) << 24) |
            (ATTR(CGA_WHITE, CGA_CYAN, 0) << 16) |
            ((uint32_t)(last & 0x1F) << 8) |
            (OSD_FIRST_ROW & 0x1F);

    osd_draw_video_select();
}

static void osd_draw_video_confirm(void)
{
    uint8_t fg = CGA_WHITE, bg = CGA_BLUE;
    uint8_t border_fg = CGA_LGRAY;

    osd_clear(fg, bg, 0);
    osd_box(0, 0, g_osd_rows - 1, g_osd_cols - 1, border_fg, bg);
    osd_hline(2, 0, g_osd_cols - 1, border_fg, bg);

    {
        const char *title = "Confirm Resolution";
        int tlen = (int)strlen(title);
        int tcol = (g_osd_cols - tlen) / 2;
        if (tcol < 2) tcol = 2;
        osd_puts(1, tcol, title, CGA_YELLOW, bg, 0);
    }

    char msg[64];
    snprintf(msg, sizeof(msg), "Switch to %s?", video_output_options[g_video_pending].label);
    int mlen = (int)strlen(msg);
    int mcol = (g_osd_cols - mlen) / 2;
    if (mcol < 2) mcol = 2;
    osd_puts(5, mcol, msg, CGA_WHITE, bg, 0);

    // Confirm / Cancel on selectable rows
    for (int c = 1; c < g_osd_cols - 1; c++) {
        osd_putchar(8, c, ' ', fg, bg, 0);
        osd_putchar(9, c, ' ', fg, bg, 0);
    }
    osd_puts(8, 4, "Yes - switch now", CGA_LGREEN, bg, 0);
    osd_puts(9, 4, "No  - keep current", CGA_LRED, bg, 0);
}

static void osd_enter_video_confirm(int pending_mode)
{
    g_video_pending = pending_mode;
    g_osd.state = OSD_STATE_VIDEO_CONFIRM;

    // FSM selectable range: rows 8-9 (Yes/No)
    volatile uint32_t *cfg1 = (volatile uint32_t *)(g_osd.base + OSD_CFG1_OFF);
    *cfg1 = (ATTR(CGA_WHITE, CGA_BLUE, 0) << 24) |
            (ATTR(CGA_WHITE, CGA_CYAN, 0) << 16) |
            ((uint32_t)(9 & 0x1F) << 8) |
            (8 & 0x1F);

    osd_draw_video_confirm();
}

// Forward declarations (defined after OSD section)
static int open_ide_image(const char *path, struct ide_drive *drv);

static void osd_handle_action(int action_row,
                               struct floppy_drive *fdd_a,
                               struct floppy_drive *fdd_b,
                               struct ide_drive *ide_drv,
                               struct ide_drive *ide_drv1)
{
    volatile uint8_t *base = g_osd.base;

    // ---- Video mode selection submenu ----
    if (g_osd.state == OSD_STATE_VIDEO_SELECT) {
        int selected = action_row - OSD_FIRST_ROW;
        if (selected < 0 || selected >= NUM_VIDEO_MODES) {
            osd_return_to_main();
            return;
        }
        if (selected == g_osd.video_output) {
            // Already current mode — just go back
            osd_return_to_main();
            return;
        }
        // Different mode selected — ask for confirmation
        osd_enter_video_confirm(selected);
        return;
    }

    // ---- Video mode confirmation dialog ----
    if (g_osd.state == OSD_STATE_VIDEO_CONFIRM) {
        if (action_row == 8) {
            // "Yes" — apply the mode switch
            g_osd.video_output = g_video_pending;
            printf("OSD: Video output switching to %s\n",
                   video_output_options[g_osd.video_output].label);
            *(volatile uint32_t *)(base + VIDEO_MODE_OFF) =
                (uint32_t)(g_osd.video_output & 0x3);
            usleep(200000);  // wait for mode switch to settle
            // Reposition OSD for new resolution
            int cols, rows, x_chars, y_chars, scale;
            osd_get_dimensions(g_osd.video_output, &cols, &rows, &x_chars, &y_chars, &scale);
            osd_setup(base, cols, rows, x_chars, y_chars, scale,
                      OSD_FIRST_ROW, OSD_LAST_ROW,
                      ATTR(CGA_WHITE, CGA_CYAN, 0),
                      ATTR(CGA_WHITE, CGA_BLUE, 0));
            osd_return_to_main();
        } else {
            // "No" — cancel
            osd_return_to_main();
        }
        return;
    }

    if (g_osd.state == OSD_STATE_FILE_BROWSER) {
        // action_row is relative to OSD grid; file index = row - FIRST_ROW + scroll
        int file_idx = (action_row - OSD_FIRST_ROW) + g_osd.file_scroll;
        if (file_idx < 0 || file_idx >= g_osd.file_count) {
            osd_return_to_main();
            return;
        }

        // If directory selected, navigate into it
        if (g_osd.file_is_dir[file_idx]) {
            char new_dir[768];
            if (strcmp(g_osd.files[file_idx], "..") == 0) {
                // Go up one level
                snprintf(new_dir, sizeof(new_dir), "%s", g_osd.browse_dir);
                char *sl = strrchr(new_dir, '/');
                if (sl && sl != new_dir) *sl = '\0';
                else snprintf(new_dir, sizeof(new_dir), "/");
            } else {
                snprintf(new_dir, sizeof(new_dir), "%s/%s",
                         g_osd.browse_dir, g_osd.files[file_idx]);
            }
            // Determine extensions for rescan
            const char *floppy_exts[] = { ".img", ".ima" };
            const char *hdd_exts[] = { ".img", ".hdd", ".vhd" };
            const char *cdrom_exts[] = { ".iso", ".img" };
            const char **exts;
            int num_exts;
            if (g_osd.browser_target == MENU_FLOPPY_A || g_osd.browser_target == MENU_FLOPPY_B) {
                exts = floppy_exts; num_exts = 2;
            } else if (g_osd.browser_target == MENU_CDROM) {
                exts = cdrom_exts; num_exts = 2;
            } else {
                exts = hdd_exts; num_exts = 3;
            }
            g_osd.file_scroll = 0;
            scan_directory(new_dir, exts, num_exts);

            int last = OSD_FIRST_ROW + (g_osd.file_count < BROWSER_VISIBLE ? g_osd.file_count : BROWSER_VISIBLE) - 1;
            if (last < OSD_FIRST_ROW) last = OSD_FIRST_ROW;
            volatile uint32_t *cfg1 = (volatile uint32_t *)(g_osd.base + OSD_CFG1_OFF);
            *cfg1 = (ATTR(CGA_LGRAY, CGA_BLUE, 0) << 24) |
                    (ATTR(CGA_WHITE, CGA_CYAN, 0) << 16) |
                    ((uint32_t)(last & 0x1F) << 8) |
                    (OSD_FIRST_ROW & 0x1F);

            osd_draw_file_browser();
            return;
        }

        // <none> selected — eject/remove the current image
        if (strcmp(g_osd.files[file_idx], "<none>") == 0) {
            if (g_osd.browser_target == MENU_FLOPPY_A) {
                if (fdd_a->fp) { fclose(fdd_a->fp); fdd_a->fp = NULL; }
                fdd_a->total_sectors = 0;
                fdd_a->cmos_type = 0;
                mgmt_write_reg(base, FDD0_REG(0), 0);  // mark not present
                init_cmos_floppy(base, fdd_a, fdd_b);
                g_osd.floppy_a_path[0] = '\0';
                printf("OSD: Floppy A ejected\n");
            } else if (g_osd.browser_target == MENU_FLOPPY_B) {
                if (fdd_b->fp) { fclose(fdd_b->fp); fdd_b->fp = NULL; }
                fdd_b->total_sectors = 0;
                fdd_b->cmos_type = 0;
                mgmt_write_reg(base, FDD1_REG(0), 0);  // mark not present
                init_cmos_floppy(base, fdd_a, fdd_b);
                g_osd.floppy_b_path[0] = '\0';
                printf("OSD: Floppy B ejected\n");
            } else if (g_osd.browser_target == MENU_IDE_HDD0) {
                g_osd.ide0_path[0] = '\0';
                printf("OSD: IDE HDD 0 ejected (takes effect on reboot)\n");
            } else if (g_osd.browser_target == MENU_IDE_HDD1) {
                g_osd.ide1_path[0] = '\0';
                printf("OSD: IDE HDD 1 ejected (takes effect on reboot)\n");
            } else if (g_osd.browser_target == MENU_CDROM) {
                g_osd.cdrom_path[0] = '\0';
                printf("OSD: CD-ROM ejected (takes effect on reboot)\n");
            }
            osd_return_to_main();
            return;
        }

        // File selected — build full path
        char full_path[768];
        snprintf(full_path, sizeof(full_path), "%s/%s",
                 g_osd.browse_dir, g_osd.files[file_idx]);

        if (g_osd.browser_target == MENU_FLOPPY_A) {
            if (swap_floppy_image(fdd_a, base, full_path, 0, fdd_b) == 0)
                snprintf(g_osd.floppy_a_path, sizeof(g_osd.floppy_a_path), "%s", full_path);
        } else if (g_osd.browser_target == MENU_FLOPPY_B) {
            if (swap_floppy_image(fdd_b, base, full_path, 1, fdd_a) == 0)
                snprintf(g_osd.floppy_b_path, sizeof(g_osd.floppy_b_path), "%s", full_path);
        } else if (g_osd.browser_target == MENU_IDE_HDD0) {
            snprintf(g_osd.ide0_path, sizeof(g_osd.ide0_path), "%s", full_path);
            printf("OSD: IDE HDD 0 set to '%s' (requires reboot)\n", full_path);
        } else if (g_osd.browser_target == MENU_IDE_HDD1) {
            snprintf(g_osd.ide1_path, sizeof(g_osd.ide1_path), "%s", full_path);
            printf("OSD: IDE HDD 1 set to '%s' (requires reboot)\n", full_path);
        } else if (g_osd.browser_target == MENU_CDROM) {
            snprintf(g_osd.cdrom_path, sizeof(g_osd.cdrom_path), "%s", full_path);
            printf("OSD: CD-ROM set to '%s' (requires reboot)\n", full_path);
        }

        osd_return_to_main();
        return;
    }

    // Main menu actions
    int item = action_row - OSD_FIRST_ROW;
    switch (item) {
    case MENU_REBOOT: {
        printf("OSD: rebooting ao486...\n");
        // Force close OSD
        volatile uint32_t *ctrl = (volatile uint32_t *)(base + OSD_CTRL_OFF);
        *ctrl = OSD_CTRL_ENABLE | OSD_CTRL_FORCE_CLOSE;

        // Re-open IDE images: always close + re-open so path changes take effect
        if (ide_drv->fp) { fclose(ide_drv->fp); ide_drv->fp = NULL; }
        memset(ide_drv, 0, sizeof(*ide_drv));
        if (g_osd.ide0_path[0]) {
            if (open_ide_image(g_osd.ide0_path, ide_drv) < 0)
                printf("OSD: warning — could not open IDE image '%s'\n", g_osd.ide0_path);
        }

        if (ide_drv1->fp) { fclose(ide_drv1->fp); ide_drv1->fp = NULL; }
        memset(ide_drv1, 0, sizeof(*ide_drv1));
        if (g_osd.ide1_path[0]) {
            if (open_ide_image(g_osd.ide1_path, ide_drv1) < 0)
                printf("OSD: warning — could not open IDE image 1 '%s'\n", g_osd.ide1_path);
        }

        // Re-open CD-ROM image
        if (cdrom_drv.fp) { fclose(cdrom_drv.fp); cdrom_drv.fp = NULL; }
        memset(&cdrom_drv, 0, sizeof(cdrom_drv));
        if (g_osd.cdrom_path[0]) {
            if (open_cdrom_image(g_osd.cdrom_path, &cdrom_drv) != 0)
                printf("OSD: warning — could not open CD-ROM '%s'\n", g_osd.cdrom_path);
        }
        cdrom_state = CDROM_STATE_IDLE;

        // Re-open floppy B if path changed
        if (g_osd.floppy_b_path[0] && !fdd_b->fp) {
            open_floppy_image(g_osd.floppy_b_path, fdd_b);
        } else if (!g_osd.floppy_b_path[0] && fdd_b->fp) {
            fclose(fdd_b->fp);
            memset(fdd_b, 0, sizeof(*fdd_b));
        }

        // Apply boot order BEFORE reset so BIOS sees it during early POST
        osd_apply_boot_order(base);

        // Apply video output mode
        *(volatile uint32_t *)(base + VIDEO_MODE_OFF) = (uint32_t)(g_osd.video_output & 0x3);
        printf("OSD: Video mode set to %s\n", video_output_options[g_osd.video_output].label);

        // Apply CPU speed change
        {
            int spd = cpu_speed_options[g_osd.cpu_speed].index;
            printf("OSD: setting CPU speed to %s...\n", cpu_speed_options[g_osd.cpu_speed].label);
            *(volatile uint32_t *)(base + CPU_SPEED_OFF) = (uint32_t)(spd & 0x7);
            int tmout = 500;
            while (tmout-- > 0) {
                uint32_t reg = *(volatile uint32_t *)(base + CPU_SPEED_OFF);
                uint32_t ack = (reg >> 4) & 0x7;
                uint32_t busy = (reg >> 8) & 0x1;
                uint32_t locked = (reg >> 9) & 0x1;
                if (!busy && ack == (uint32_t)spd && locked) {
                    uint32_t rate = *(volatile uint32_t *)(base + CPU_CLK_RATE_OFF) & 0x0FFFFFFF;
                    printf("OSD: CPU speed set: %u MHz\n", rate / 1000000);
                    break;
                }
                usleep(1000);
            }
            if (tmout <= 0)
                fprintf(stderr, "OSD: CPU speed change timeout!\n");
        }

        volatile uint32_t *core_ctrl = (volatile uint32_t *)(base + CORE_CTRL_OFF);
        uint32_t c = *core_ctrl;
        *core_ctrl = c | CORE_CTRL_RESET;
        usleep(100000);
        *core_ctrl = c & ~CORE_CTRL_RESET;
        usleep(50000);

        if (wait_for_ao486_ready(base, "OSD", 1000) == 0)
            reconfigure_ide_and_floppy_after_reset(base, ide_drv, ide_drv1, fdd_a, fdd_b, 1);

        *ctrl = OSD_CTRL_ENABLE;  // remove force_close
        printf("OSD: reboot complete\n");
        break;
    }

    case MENU_FLOPPY_A:
    case MENU_FLOPPY_B: {
        osd_enter_file_browser(item, g_osd.floppy_dir);
        break;
    }
    case MENU_IDE_HDD0:
    case MENU_IDE_HDD1: {
        // Derive IDE directory from IDE image path, fall back to floppy dir
        char ide_dir[512];
        const char *src = (item == MENU_IDE_HDD0) ? g_osd.ide0_path : g_osd.ide1_path;
        if (src[0]) {
            snprintf(ide_dir, sizeof(ide_dir), "%s", src);
            char *sl = strrchr(ide_dir, '/');
            if (sl) *sl = '\0';
            else snprintf(ide_dir, sizeof(ide_dir), "%s", g_osd.floppy_dir);
        } else {
            snprintf(ide_dir, sizeof(ide_dir), "%s", g_osd.floppy_dir);
        }
        osd_enter_file_browser(item, ide_dir);
        break;
    }

    case MENU_CDROM: {
        // Derive CD-ROM directory from cdrom path, fall back to floppy dir
        char cd_dir[512];
        if (g_osd.cdrom_path[0]) {
            snprintf(cd_dir, sizeof(cd_dir), "%s", g_osd.cdrom_path);
            char *sl = strrchr(cd_dir, '/');
            if (sl) *sl = '\0';
            else snprintf(cd_dir, sizeof(cd_dir), "%s", g_osd.floppy_dir);
        } else {
            snprintf(cd_dir, sizeof(cd_dir), "%s", g_osd.floppy_dir);
        }
        osd_enter_file_browser(item, cd_dir);
        break;
    }

    case MENU_BOOT_ORDER:
        g_osd.boot_order = (g_osd.boot_order + 1) % NUM_BOOT_COMBOS;
        osd_apply_boot_order(base);
        osd_draw_main_menu();
        break;

    case MENU_CPU_SPEED:
        g_osd.cpu_speed = (g_osd.cpu_speed + 1) % NUM_CPU_SPEEDS;
        printf("OSD: CPU speed set to %s (applied on reboot)\n", cpu_speed_options[g_osd.cpu_speed].label);
        osd_draw_main_menu();
        break;

    case MENU_VIDEO_OUTPUT:
        osd_enter_video_select();
        break;

    case MENU_DATETIME:
        osd_set_rtc_from_system(base);
        osd_draw_main_menu();
        break;

    case MENU_SAVE_CONFIG:
        osd_save_config();
        // Brief visual feedback
        osd_puts(13, 2, "Config saved!", CGA_LGREEN, CGA_BLUE, 0);
        break;
    }
}

static void osd_handle_back(void)
{
    if (g_osd.state == OSD_STATE_FILE_BROWSER ||
        g_osd.state == OSD_STATE_VIDEO_SELECT ||
        g_osd.state == OSD_STATE_VIDEO_CONFIRM) {
        osd_return_to_main();
    }
    // In main menu, back does nothing (FSM handles close via Select+Start)
}

static void osd_poll(struct floppy_drive *fdd_a, struct floppy_drive *fdd_b,
                     struct ide_drive *ide_drv, struct ide_drive *ide_drv1)
{
    volatile uint32_t *trigger = (volatile uint32_t *)(g_osd.base + OSD_TRIGGER_OFF);
    uint32_t trig = *trigger;

    if (trig & OSD_TRIG_ACTION) {
        int row = (trig & OSD_TRIG_ROW_MASK) >> OSD_TRIG_ROW_SHIFT;
        *trigger = OSD_TRIG_ACTION;  // W1C: clear action pending
        osd_handle_action(row, fdd_a, fdd_b, ide_drv, ide_drv1);
    }
    if (trig & OSD_TRIG_BACK) {
        *trigger = OSD_TRIG_BACK;  // W1C: clear back pending
        osd_handle_back();
    }
    if (trig & OSD_TRIG_SCROLL_DOWN) {
        *trigger = OSD_TRIG_SCROLL_DOWN;
        if (g_osd.state == OSD_STATE_FILE_BROWSER &&
            g_osd.file_scroll + BROWSER_VISIBLE < g_osd.file_count) {
            g_osd.file_scroll++;
            osd_draw_file_browser();
        }
    }
    if (trig & OSD_TRIG_SCROLL_UP) {
        *trigger = OSD_TRIG_SCROLL_UP;
        if (g_osd.state == OSD_STATE_FILE_BROWSER && g_osd.file_scroll > 0) {
            g_osd.file_scroll--;
            osd_draw_file_browser();
        }
    }
}

// ---------------------------------------------------------------------------
// Combined IDE + Floppy service loop
// ---------------------------------------------------------------------------
static int open_ide_image(const char *path, struct ide_drive *drv)
{
    memset(drv, 0, sizeof(*drv));
    if (!path || !path[0]) return 0;  // no image — leave fp=NULL

    drv->fp = fopen(path, "r+b");
    if (!drv->fp) {
        fprintf(stderr, "Cannot open IDE image '%s': %s\n", path, strerror(errno));
        return -1;
    }

    fseek(drv->fp, 0, SEEK_END);
    long fsize = ftell(drv->fp);
    fseek(drv->fp, 0, SEEK_SET);

    if (fsize <= 0) {
        fprintf(stderr, "IDE image '%s' is empty\n", path);
        fclose(drv->fp); drv->fp = NULL;
        return -1;
    }

    drv->total_sectors = (uint32_t)(fsize / 512);
    drv->spt = 63;
    drv->heads = 16;
    drv->cylinders = drv->total_sectors / (drv->heads * drv->spt);
    if (drv->cylinders == 0) drv->cylinders = 1;
    drv->log_cylinders = drv->cylinders;
    drv->log_heads = drv->heads;
    drv->log_spt = drv->spt;
    build_identify(drv);

    printf("IDE: '%s' %uMB\n", path, drv->total_sectors / 2048);
    return 0;
}

// ===========================================================================
// CD-ROM ATAPI emulation — secondary channel handlers
// ===========================================================================

// Initialize the secondary IDE channel with ATAPI signature or clear it.
static void cdrom_init_secondary(volatile uint8_t *base, struct cdrom_drive *cd)
{
    if (cd && cd->fp) {
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 6), 0x0009);  // master present
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 0), 0x0001);  // blk_size = 256 words
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 1), 0x0101);  // ATAPI sig: sc=1, sn=1
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 2), 0xEB14);  // ATAPI sig cylinder
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 5),
                        IDE_ST_DRDY | IDE_ST_DSC);                     // no IRQ on init
        printf("CDROM: secondary channel initialized (ATAPI signature 0xEB14)\n");
    } else {
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 6), 0x0008);  // clear master present (bit3=strobe, bits[1:0]=0)
        printf("CDROM: secondary channel cleared (no CD-ROM)\n");
    }
}

// ATAPI ABORT — device rejects an unsupported command.
static void atapi_abort(volatile uint8_t *base, uint8_t cmd_code)
{
    // error = ABRT (0x04), status = DRDY|ERR|IRQ
    ide_set_regs_ch(base, IDE_SECONDARY, 0x01, 0x04,
                     0, 0, 0xEB14, 0x00, 0, 0x40 | 0x01);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 5),
                    IDE_ST_DRDY | IDE_ST_ERR | IDE_ST_IRQ);
    if (g_verbose) printf("CDROM: ABORT cmd=0x%02X\n", cmd_code);
}

// Set CHECK CONDITION sense data for the next REQUEST SENSE.
static void cdrom_set_sense(struct cdrom_drive *cd,
                              uint8_t key, uint8_t asc, uint8_t ascq)
{
    cd->sense_key = key;
    cd->asc = asc;
    cd->ascq = ascq;
}

// Send a data response (up to 512 bytes) to the CPU via the secondary channel.
// Uses the reg0/reg4 blk_size override for exact word count so ide.v's n_data
// counter matches the actual transfer length — critical for short responses
// (INQUIRY=36B, sense=18B, TOC=20B) where the driver reads fewer than 256 words.
static void atapi_send_data(volatile uint8_t *base, const uint8_t *data,
                              int byte_count)
{
    if (byte_count > 512) byte_count = 512;
    uint16_t word_count = (uint16_t)((byte_count + 1) / 2);

    // Pad to full word count, zero-fill remainder
    uint8_t buf[512];
    memset(buf, 0, 512);
    memcpy(buf, data, byte_count);

    // Use reg0/reg4 override for exact blk_size:
    //   reg0 io_size=0x80 sets blk_size[15]=1
    //   reg4 sets exact word count
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 0), ((uint16_t)0x00 << 8) | 0x80);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 1), 0x0002);  // interrupt reason: I/O=1, C/D=0
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 2), (uint16_t)byte_count);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 3), 0x0000);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 4), word_count);
    // No LAST_READ — we need DATA_XFER callback to issue atapi_complete_ok()
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 5),
                    IDE_ST_DRDY | IDE_ST_DRQ | IDE_ST_DSC | IDE_ST_FAST_READ | IDE_ST_IRQ);

    // Buffer after reg5 — write at least word_count words
    const uint16_t *w = (const uint16_t *)buf;
    for (int i = 0; i < word_count; i++)
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 15), w[i]);

    // After CPU reads the data, DATA_XFER will fire — complete the command then
    cdrom_state = CDROM_STATE_SHORT_RESP;
}

// Complete a SCSI command with no data phase (just status).
static void atapi_complete_ok(volatile uint8_t *base)
{
    // status = DRDY|IRQ, interrupt reason = I/O=1, C/D=1 (command complete)
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 0), ((uint16_t)0x00 << 8) | 0x01);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 1), 0x0003);  // I/O=1, C/D=1
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 2), 0x0000);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 3), 0x0000);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 4), 0x0000);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 5),
                    IDE_ST_DRDY | IDE_ST_DSC | IDE_ST_IRQ);

    // Post-completion state dump
    uint16_t pc_r5 = mgmt_read_reg(base, IDE_CH_REG(IDE_SECONDARY, 5));
    uint16_t pc_r7 = mgmt_read_reg(base, IDE_CH_REG(IDE_SECONDARY, 7));
    uint32_t pc_req = ide1_get_request(base);
    printf("CDROM: post-complete r5=%04X r7=%04X req=%u\n", pc_r5, pc_r7, pc_req);
}

// Complete with CHECK CONDITION.
static void atapi_check_condition(volatile uint8_t *base, struct cdrom_drive *cd,
                                    uint8_t key, uint8_t asc, uint8_t ascq)
{
    cdrom_set_sense(cd, key, asc, ascq);
    // error register: sense_key << 4
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 0), ((uint16_t)(key << 4) << 8) | 0x01);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 1), 0x0003);  // I/O=1, C/D=1
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 2), 0x0000);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 3), 0x0000);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 4), 0x0000);
    // DRDY|ERR|IRQ
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 5),
                    IDE_ST_DRDY | IDE_ST_ERR | IDE_ST_IRQ);
}

// ---------------------------------------------------------------------------
// SCSI CDB handlers
// ---------------------------------------------------------------------------

static void scsi_test_unit_ready(volatile uint8_t *base, struct cdrom_drive *cd)
{
    if (cd->medium_present) {
        atapi_complete_ok(base);
    } else {
        atapi_check_condition(base, cd, 0x02, 0x3A, 0x00);  // NOT READY, medium not present
    }
}

static void scsi_request_sense(volatile uint8_t *base, struct cdrom_drive *cd,
                                 const uint8_t *cdb)
{
    int alloc_len = cdb[4];
    if (alloc_len == 0) alloc_len = 18;

    uint8_t sense[18];
    memset(sense, 0, 18);
    sense[0] = 0x70;             // current errors, fixed format
    sense[2] = cd->sense_key;
    sense[7] = 10;               // additional sense length
    sense[12] = cd->asc;
    sense[13] = cd->ascq;

    int send_len = alloc_len < 18 ? alloc_len : 18;
    atapi_send_data(base, sense, send_len);

    // Clear sense after reporting
    cd->sense_key = 0;
    cd->asc = 0;
    cd->ascq = 0;
}

static void scsi_inquiry(volatile uint8_t *base, struct cdrom_drive *cd,
                           const uint8_t *cdb)
{
    (void)cd;
    int alloc_len = ((int)cdb[3] << 8) | cdb[4];
    if (alloc_len == 0) alloc_len = 36;

    uint8_t inq[36];
    memset(inq, 0, 36);
    inq[0] = 0x05;              // device type: CD-ROM
    inq[1] = 0x80;              // RMB: removable
    inq[2] = 0x02;              // version: SPC (SCSI-2)
    inq[3] = 0x02;              // response data format
    inq[4] = 31;                // additional length
    memcpy(&inq[8],  "ao486   ", 8);      // vendor
    memcpy(&inq[16], "Virtual CD-ROM  ", 16); // product
    memcpy(&inq[32], "1.0 ", 4);          // revision

    int send_len = alloc_len < 36 ? alloc_len : 36;
    atapi_send_data(base, inq, send_len);
}

static void scsi_read_capacity(volatile uint8_t *base, struct cdrom_drive *cd)
{
    if (!cd->medium_present) {
        atapi_check_condition(base, cd, 0x02, 0x3A, 0x00);
        return;
    }

    uint8_t data[8];
    uint32_t last_lba = cd->total_sectors - 1;
    data[0] = (last_lba >> 24) & 0xFF;
    data[1] = (last_lba >> 16) & 0xFF;
    data[2] = (last_lba >> 8) & 0xFF;
    data[3] = last_lba & 0xFF;
    data[4] = 0x00;             // block size = 2048
    data[5] = 0x00;
    data[6] = 0x08;
    data[7] = 0x00;
    atapi_send_data(base, data, 8);
}

static void scsi_read_toc(volatile uint8_t *base, struct cdrom_drive *cd,
                            const uint8_t *cdb)
{
    if (!cd->medium_present) {
        atapi_check_condition(base, cd, 0x02, 0x3A, 0x00);
        return;
    }

    int alloc_len = ((int)cdb[7] << 8) | cdb[8];
    int format = cdb[2] & 0x0F;

    printf("CDROM: READ TOC format=%d alloc=%d\n", format, alloc_len);

    if (format == 0) {
        // Format 0: Standard TOC — track list with lead-out
        uint8_t toc[20];
        memset(toc, 0, 20);
        toc[0] = 0; toc[1] = 18;   // data length (excludes first 2 bytes)
        toc[2] = 1;                 // first track
        toc[3] = 1;                 // last track

        // Track 1 descriptor
        toc[5] = 0x14;              // ADR=1, CTRL=4 (data track)
        toc[6] = 1;                 // track number
        // LBA = 0
        toc[8] = 0; toc[9] = 0; toc[10] = 0; toc[11] = 0;

        // Lead-out (track 0xAA)
        toc[13] = 0x14;
        toc[14] = 0xAA;
        uint32_t lo = cd->total_sectors;
        toc[16] = (lo >> 24) & 0xFF;
        toc[17] = (lo >> 16) & 0xFF;
        toc[18] = (lo >> 8) & 0xFF;
        toc[19] = lo & 0xFF;

        int send_len = alloc_len < 20 ? alloc_len : 20;
        printf("CDROM: TOC0 [%02X %02X %02X %02X %02X %02X %02X %02X "
               "%02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X] send=%d\n",
               toc[0], toc[1], toc[2], toc[3], toc[4], toc[5], toc[6], toc[7],
               toc[8], toc[9], toc[10], toc[11], toc[12], toc[13], toc[14], toc[15],
               toc[16], toc[17], toc[18], toc[19], send_len);
        atapi_send_data(base, toc, send_len);

    } else if (format == 1) {
        // Format 1: Session info — first/last session + last session start
        uint8_t sess[12];
        memset(sess, 0, 12);
        sess[0] = 0; sess[1] = 10;  // data length
        sess[2] = 1;                 // first session
        sess[3] = 1;                 // last session

        // First track in last session descriptor
        sess[5] = 0x14;              // ADR=1, CTRL=4 (data track)
        sess[6] = 1;                 // first track in last session
        // Start LBA = 0
        sess[8] = 0; sess[9] = 0; sess[10] = 0; sess[11] = 0;

        int send_len = alloc_len < 12 ? alloc_len : 12;
        printf("CDROM: TOC1 [%02X %02X %02X %02X %02X %02X %02X %02X "
               "%02X %02X %02X %02X] send=%d\n",
               sess[0], sess[1], sess[2], sess[3], sess[4], sess[5],
               sess[6], sess[7], sess[8], sess[9], sess[10], sess[11], send_len);
        atapi_send_data(base, sess, send_len);

    } else {
        // Unsupported format
        printf("CDROM: READ TOC unsupported format %d\n", format);
        atapi_check_condition(base, cd, 0x05, 0x24, 0x00);  // ILLEGAL REQUEST
    }
}

static void scsi_mode_sense_10(volatile uint8_t *base, struct cdrom_drive *cd,
                                 const uint8_t *cdb)
{
    int alloc_len = ((int)cdb[7] << 8) | cdb[8];
    int page_code = cdb[2] & 0x3F;

    // Minimal mode parameter header (8 bytes)
    uint8_t resp[40];
    memset(resp, 0, sizeof(resp));

    if (page_code == 0x2A || page_code == 0x3F) {
        // Page 0x2A: CD capabilities and mechanical status
        int hdr_len = 8;
        int page_len = 20;  // 2 header + 18 data
        int total = hdr_len + page_len;

        // Mode parameter header
        resp[0] = ((total - 2) >> 8) & 0xFF;
        resp[1] = (total - 2) & 0xFF;
        resp[2] = 0;  // medium type
        resp[3] = 0;  // device-specific
        // no block descriptors

        // Page 0x2A
        resp[hdr_len + 0] = 0x2A;       // page code
        resp[hdr_len + 1] = page_len - 2;  // page length
        resp[hdr_len + 2] = 0x01;       // read CD-R
        resp[hdr_len + 3] = 0x00;       // no write
        // rest is zeros (basic read-only CD-ROM)

        int send_len = alloc_len < total ? alloc_len : total;
        atapi_send_data(base, resp, send_len);
    } else {
        // Unsupported page
        atapi_check_condition(base, cd, 0x05, 0x24, 0x00);  // ILLEGAL REQUEST, invalid field
    }
}

// Send one full 2048-byte CD sector to the secondary channel buffer.
// Uses reg0/reg4 blk_size override for 1024 words (2048 bytes) — matches
// real ATAPI behavior of one DRQ phase per CD sector.
static void cdrom_send_sector(volatile uint8_t *base, struct cdrom_drive *cd,
                                uint32_t lba)
{
    uint8_t buf[2048];
    long offset = (long)lba * 2048;
    fseek(cd->fp, offset, SEEK_SET);
    size_t got = fread(buf, 1, 2048, cd->fp);
    if (got < 2048) memset(buf + got, 0, 2048 - got);

    // Diagnostic for LBA 16 (ISO PVD)
    if (lba == 16) {
        // First 16 bytes — expect 01 43 44 30 30 31 (type + "CD001")
        printf("CDROM: LBA16 hdr [%02X %02X %02X %02X %02X %02X %02X %02X "
               "%02X %02X %02X %02X %02X %02X %02X %02X]\n",
               buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7],
               buf[8], buf[9], buf[10], buf[11], buf[12], buf[13], buf[14], buf[15]);
        // Root directory record at bytes 156-171 (first 16 bytes of 34-byte record)
        printf("CDROM: LBA16 rootdir @156 [%02X %02X %02X %02X %02X %02X %02X %02X "
               "%02X %02X %02X %02X %02X %02X %02X %02X]\n",
               buf[156], buf[157], buf[158], buf[159], buf[160], buf[161], buf[162], buf[163],
               buf[164], buf[165], buf[166], buf[167], buf[168], buf[169], buf[170], buf[171]);
    }

    // Regs first: use reg0/reg4 override for 1024-word blk_size
    //   reg0 io_size=0x80 sets blk_size[15]=1, then reg4=1024 sets exact count
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 0), ((uint16_t)0x00 << 8) | 0x80);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 1), 0x0002);  // I/O=1, C/D=0
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 2), 2048);    // byte count = 2048
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 3), 0x0000);
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 4), 1024);    // blk_size = 1024 words
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 5),
                    IDE_ST_DRDY | IDE_ST_DRQ | IDE_ST_DSC | IDE_ST_FAST_READ | IDE_ST_IRQ);

    // Buffer after reg5 — write 1024 words (2048 bytes)
    const uint16_t *w = (const uint16_t *)buf;
    for (int i = 0; i < 1024; i++)
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 15), w[i]);

    // Readback verify for LBA 16: read back key PVD areas from guest-visible buffer.
    // mgmt_cnt resets on non-15 read, then increments on each reg15 read.
    if (lba == 16) {
        mgmt_read_reg(base, IDE_CH_REG(IDE_SECONDARY, 0));  // reset mgmt_cnt
        uint16_t rb[95];  // words 0-94 = bytes 0-189
        for (int i = 0; i < 95; i++)
            rb[i] = mgmt_read_reg(base, IDE_CH_REG(IDE_SECONDARY, 15));

        // Bytes 0-15: PVD header (expect 01 43 44 30 30 31)
        uint8_t *b = (uint8_t *)rb;
        printf("CDROM: rb hdr [%02X %02X %02X %02X %02X %02X %02X %02X "
               "%02X %02X %02X %02X %02X %02X %02X %02X]\n",
               b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
               b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
        // Bytes 132-155: path table fields
        printf("CDROM: rb pathtbl @132 [%02X %02X %02X %02X %02X %02X %02X %02X "
               "%02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X]\n",
               b[132], b[133], b[134], b[135], b[136], b[137], b[138], b[139],
               b[140], b[141], b[142], b[143], b[144], b[145], b[146], b[147],
               b[148], b[149], b[150], b[151], b[152], b[153], b[154], b[155]);
        // Bytes 156-189: full root directory record (34 bytes)
        printf("CDROM: rb rootdir @156 [%02X %02X %02X %02X %02X %02X %02X %02X "
               "%02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X "
               "%02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X]\n",
               b[156], b[157], b[158], b[159], b[160], b[161], b[162], b[163],
               b[164], b[165], b[166], b[167], b[168], b[169], b[170], b[171],
               b[172], b[173], b[174], b[175], b[176], b[177], b[178], b[179],
               b[180], b[181], b[182], b[183], b[184], b[185], b[186], b[187],
               b[188], b[189]);
    }
}

// Start a READ(10) multi-sector transfer.
static void scsi_read_10_start(volatile uint8_t *base, struct cdrom_drive *cd,
                                 const uint8_t *cdb)
{
    if (!cd->medium_present) {
        atapi_check_condition(base, cd, 0x02, 0x3A, 0x00);
        return;
    }

    uint32_t lba = ((uint32_t)cdb[2] << 24) | ((uint32_t)cdb[3] << 16) |
                   ((uint32_t)cdb[4] << 8) | cdb[5];
    uint16_t xfer_len = ((uint16_t)cdb[7] << 8) | cdb[8];

    if (xfer_len == 0) {
        atapi_complete_ok(base);
        return;
    }

    if (lba + xfer_len > cd->total_sectors) {
        atapi_check_condition(base, cd, 0x05, 0x21, 0x00);  // LBA out of range
        return;
    }

    cdrom_xfer.lba = lba;
    cdrom_xfer.sectors_left = xfer_len;
    cdrom_state = CDROM_STATE_SEND_DATA;

    printf("CDROM: READ(10) LBA=%u len=%u\n", lba, xfer_len);

    // Send first full 2048-byte CD sector
    cdrom_send_sector(base, cd, lba);
    cdrom_xfer.lba++;
    cdrom_xfer.sectors_left--;
}

// Continue a multi-sector READ(10) transfer — called on DATA_XFER when in SEND_DATA state.
// One DATA_XFER per CD sector (2048 bytes) now, no sub-sector splitting.
static void scsi_read_10_continue(volatile uint8_t *base, struct cdrom_drive *cd)
{
    if (cdrom_xfer.sectors_left <= 0) {
        // Transfer complete
        cdrom_state = CDROM_STATE_IDLE;
        printf("CDROM: READ(10) complete\n");
        atapi_complete_ok(base);
        return;
    }

    // Send next full 2048-byte CD sector
    cdrom_send_sector(base, cd, cdrom_xfer.lba);
    cdrom_xfer.lba++;
    cdrom_xfer.sectors_left--;
}

// ---------------------------------------------------------------------------
// Dispatch a 12-byte SCSI CDB received via PACKET command.
// ---------------------------------------------------------------------------
static void handle_atapi_scsi_cdb(volatile uint8_t *base, struct cdrom_drive *cd,
                                    const uint8_t *cdb)
{
    uint8_t opcode = cdb[0];

    if (1)  // always log SCSI opcodes for now
        printf("CDROM: SCSI opcode=0x%02X\n", opcode);

    switch (opcode) {
    case 0x00:  // TEST UNIT READY
        scsi_test_unit_ready(base, cd);
        break;
    case 0x03:  // REQUEST SENSE
        scsi_request_sense(base, cd, cdb);
        break;
    case 0x12:  // INQUIRY
        scsi_inquiry(base, cd, cdb);
        break;
    case 0x1B:  // START/STOP UNIT
    case 0x1E:  // PREVENT/ALLOW MEDIUM REMOVAL
        atapi_complete_ok(base);
        break;
    case 0x25:  // READ CAPACITY
        scsi_read_capacity(base, cd);
        break;
    case 0x28:  // READ(10)
        scsi_read_10_start(base, cd, cdb);
        break;
    case 0x43:  // READ TOC
        scsi_read_toc(base, cd, cdb);
        break;
    case 0x5A:  // MODE SENSE(10)
        scsi_mode_sense_10(base, cd, cdb);
        break;
    default:
        if (g_verbose)
            printf("CDROM: unsupported SCSI opcode 0x%02X\n", opcode);
        atapi_check_condition(base, cd, 0x05, 0x20, 0x00);  // ILLEGAL REQUEST, invalid command
        break;
    }
}

// ---------------------------------------------------------------------------
// Secondary channel (CD-ROM) command handlers
// ---------------------------------------------------------------------------

static void handle_secondary_reset(volatile uint8_t *base)
{
    // Ack the reset, re-write ATAPI signature
    if (cdrom_drv.fp) {
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 1), 0x0101);
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 2), 0xEB14);
    }
    mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 5),
                    IDE_ST_DRDY | IDE_ST_DSC);  // no IRQ on reset ack
    cdrom_state = CDROM_STATE_IDLE;
}

static void handle_secondary_new_command(volatile uint8_t *base)
{
    struct ide_cmd cmd;
    ide_read_cmd_ch(base, IDE_SECONDARY, &cmd);

    printf("CDROM: cmd=0x%02X drv=0x%02X\n", cmd.command, cmd.drv_head);

    switch (cmd.command) {
    case ATA_CMD_IDENTIFY:  // 0xEC — ATAPI devices reject this
        atapi_abort(base, cmd.command);
        break;

    case ATA_CMD_IDENTIFY_PKT: {  // 0xA1 — IDENTIFY PACKET DEVICE
        if (!cdrom_drv.fp) {
            atapi_abort(base, cmd.command);
            break;
        }
        // Match ATA IDENTIFY ordering: buffer first (while BSY holds off CPU),
        // then regs with LAST_READ (one-shot identify, not streaming read).
        // BSY is set by ide.v when the command was written — it stays high
        // until we write reg5, so the CPU can't read stale buffer data.
        ide_write_buffer_ch(base, IDE_SECONDARY, (const uint8_t *)cdrom_drv.identify);
        ide_set_regs_ch(base, IDE_SECONDARY, 0x01, 0x00,
                         0, 1, 0x0000, 0xA0, 0,
                         0x5E);  // DRDY|DSC|DRQ|IRQ|LAST_READ — same as ATA IDENTIFY
        if (g_verbose) printf("CDROM: IDENTIFY PACKET DEVICE sent\n");
        break;
    }

    case ATA_CMD_PACKET: {  // 0xA0 — PACKET command, phase 1: request CDB
        if (!cdrom_drv.fp) {
            atapi_abort(base, cmd.command);
            break;
        }
        // Set blk_size = 6 words (12 bytes) via reg0/reg4 trick:
        // reg0 io_size=0x80 sets blk_size[15]=1, then reg4 sets exact count
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 0), ((uint16_t)0x00 << 8) | 0x80);
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 4), 0x0006);
        // Interrupt reason: C/D=1, I/O=0 (command transfer to device)
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 1), 0x0001);  // interrupt reason: C/D=1, I/O=0
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 2), 0x0000);
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 3), 0x0000);
        // Status: DRQ so CPU can write the 12-byte CDB (no IRQ per ATAPI spec)
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 5),
                        IDE_ST_DRQ);  // DRQ only, no IRQ
        cdrom_state = CDROM_STATE_RECV_CDB;
        break;
    }

    case ATA_CMD_SET_FEATURES:
    case ATA_CMD_IDLE_IMMEDIATE:
        // Accept silently
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 5),
                        IDE_ST_DRDY | IDE_ST_IRQ);
        break;

    default:
        atapi_abort(base, cmd.command);
        break;
    }
}

static void handle_secondary_data_xfer(volatile uint8_t *base)
{
    if (cdrom_state == CDROM_STATE_RECV_CDB) {
        // CPU has written the 12-byte CDB to the data register.
        // Read 6 words (12 bytes) from the buffer.
        uint8_t cdb[12];
        uint16_t *w = (uint16_t *)cdb;
        for (int i = 0; i < 6; i++)
            w[i] = mgmt_read_reg(base, IDE_CH_REG(IDE_SECONDARY, 15));

        cdrom_state = CDROM_STATE_IDLE;
        printf("CDROM: CDB recv [%02X %02X %02X %02X %02X %02X ...]\n",
               cdb[0], cdb[1], cdb[2], cdb[3], cdb[4], cdb[5]);
        handle_atapi_scsi_cdb(base, &cdrom_drv, cdb);

    } else if (cdrom_state == CDROM_STATE_SEND_DATA) {
        // Continue multi-sector READ(10) transfer
        printf("CDROM: DATA_XFER send lba=%u left=%d\n",
               cdrom_xfer.lba, cdrom_xfer.sectors_left);
        scsi_read_10_continue(base, &cdrom_drv);

    } else if (cdrom_state == CDROM_STATE_SHORT_RESP) {
        // Short response (INQUIRY, TOC, sense, etc.) consumed — send completion
        cdrom_state = CDROM_STATE_IDLE;
        printf("CDROM: short response complete\n");
        atapi_complete_ok(base);

    } else {
        // Spurious DATA_XFER — just ack
        printf("CDROM: DATA_XFER spurious (state=%d)\n", cdrom_state);
        mgmt_write_reg(base, IDE_CH_REG(IDE_SECONDARY, 5),
                        IDE_ST_DRDY);
    }
}

// ===========================================================================

static int combined_service_loop(volatile uint8_t *base,
                                  const char *ide_image_path,
                                  const char *ide1_image_path,
                                  const char *floppy_image_path,
                                  int do_reset)
{
    // --- Open IDE images (optional) ---
    struct ide_drive ide_drv;
    if (open_ide_image(ide_image_path, &ide_drv) < 0)
        return 1;

    struct ide_drive ide_drv1;
    memset(&ide_drv1, 0, sizeof(ide_drv1));
    if (ide1_image_path && ide1_image_path[0]) {
        printf("IDE1: opening slave image '%s'\n", ide1_image_path);
        if (open_ide_image(ide1_image_path, &ide_drv1) < 0) {
            if (ide_drv.fp) fclose(ide_drv.fp);
            return 1;
        }
    } else {
        printf("IDE1: no slave image specified\n");
    }

    // --- Open floppy images (optional) ---
    struct floppy_drive fdd_drv;
    memset(&fdd_drv, 0, sizeof(fdd_drv));
    if (floppy_image_path && floppy_image_path[0]) {
        if (open_floppy_image(floppy_image_path, &fdd_drv) != 0) {
            if (ide_drv.fp) fclose(ide_drv.fp);
            return 1;
        }
    }
    struct floppy_drive fdd_b_drv;
    memset(&fdd_b_drv, 0, sizeof(fdd_b_drv));
    // Floppy B path comes from OSD config (loaded later), opened after osd_load_config

    // --- Pre-flight checks ---
    volatile uint32_t *core_ctrl_reg = (volatile uint32_t *)(base + CORE_CTRL_OFF);
    uint32_t ctrl = *core_ctrl_reg;
    uint32_t diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);

    if (!(ctrl & CORE_CTRL_ROM_LOADED)) {
        fprintf(stderr, "Service: ERROR — rom_loaded is not set!\n");
        if (ide_drv.fp) fclose(ide_drv.fp);
        if (ide_drv1.fp) fclose(ide_drv1.fp);
        if (fdd_drv.fp) fclose(fdd_drv.fp);
        if (fdd_b_drv.fp) fclose(fdd_b_drv.fp);
        return 1;
    }

    if (wait_for_ao486_ready(base, "Service", 1000) != 0) {
        if (ide_drv.fp) fclose(ide_drv.fp);
        if (ide_drv1.fp) fclose(ide_drv1.fp);
        if (fdd_drv.fp) fclose(fdd_drv.fp);
        if (fdd_b_drv.fp) fclose(fdd_b_drv.fp);
        return 1;
    }

    // Default video output to 1080p (matches RTL bridge register default).
    // osd_load_config() will override from saved config if it exists.
    g_osd.video_output = 1;

    // Load OSD config early so boot_order is available for CMOS setup
    osd_load_config();

    // Apply saved video output mode to bridge register (takes effect immediately
    // since the mode LUT in RTL reads from this register at startup)
    *(volatile uint32_t *)(base + VIDEO_MODE_OFF) = (uint32_t)(g_osd.video_output & 0x3);
    printf("Video output mode: %s (index %d)\n",
           video_output_options[g_osd.video_output].label, g_osd.video_output);

    // --- Configure drives + CMOS + RTC + boot order (BEFORE reset) ---
    // All mgmt writes must complete before CPU starts POST to avoid contention.
    if (ide_drv.fp || ide_drv1.fp) {
        // Always mark both master+slave present (0x0099) so the BIOS can probe
        // the slave and get a response.  Without slave present, the RTL won't
        // generate IDE_REQ_NEW_CMD for slave accesses and the BIOS hangs.
        // The command handler returns empty IDENTIFY for absent drives.
        printf("IDE: present reg = 0x0099 (drv0=%s drv1=%s)\n",
               ide_drv.fp ? "YES" : "no", ide_drv1.fp ? "YES" : "no");
        mgmt_write_reg(base, IDE0_REG(6), 0x0099);
        mgmt_write_reg(base, IDE0_REG(0), 0x0001);   // blk_size = 256 words
        mgmt_write_reg(base, IDE0_REG(1), 0x0101);   // ATA signature
        mgmt_write_reg(base, IDE0_REG(2), 0x0000);   // cylinder=0
        init_cmos_hdd(base, &ide_drv, &ide_drv1);
    } else {
        printf("IDE: no drives — present reg = 0x0088\n");
        mgmt_write_reg(base, IDE0_REG(6), 0x0088);   // no drives present
    }
    init_cmos_memory(base);
    // Open floppy B from OSD config if set
    if (g_osd.floppy_b_path[0]) {
        if (open_floppy_image(g_osd.floppy_b_path, &fdd_b_drv) != 0)
            printf("Warning: could not open floppy B '%s'\n", g_osd.floppy_b_path);
    }
    if (fdd_drv.fp)
        configure_floppy_drive(base, &fdd_drv, 0);
    else
        mgmt_write_reg(base, FDD0_REG(0), 0);  // clear stale media_present
    if (fdd_b_drv.fp)
        configure_floppy_drive(base, &fdd_b_drv, 1);
    else
        mgmt_write_reg(base, FDD1_REG(0), 0);  // clear stale media_present
    init_cmos_floppy(base, &fdd_drv, &fdd_b_drv);

    // Open CD-ROM from config (secondary channel)
    memset(&cdrom_drv, 0, sizeof(cdrom_drv));
    if (g_osd.cdrom_path[0]) {
        if (open_cdrom_image(g_osd.cdrom_path, &cdrom_drv) != 0)
            printf("Warning: could not open CD-ROM '%s'\n", g_osd.cdrom_path);
    }
    cdrom_init_secondary(base, &cdrom_drv);

    osd_set_rtc_from_system(base);
    osd_apply_boot_order(base);
    {
        volatile uint32_t *cfg0 = (volatile uint32_t *)(base + CFG0_OFF);
        uint32_t c = *cfg0;
        printf("Boot order: %s, %s\n",
               boot_dev_name((c >> CFG0_FLOPPY_SHIFT) & 3),
               boot_dev_name((c >> CFG0_BOOT_SHIFT) & 3));
    }

    // --- Initialize peripherals BEFORE reset ---
    // Keyboard, gamepad, and OSD init must complete before the hw reset so
    // the poll loop can start immediately after reconfigure — any gap between
    // reconfigure and the poll loop is a window where BIOS commands go
    // unserviced, which can cause the BIOS to mark the drive as failed.
    struct sigaction sa;
    sa.sa_handler = ide_sigint_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, NULL);
    ide_running = 1;

    keyboard_open_devices();
    gamepad_open();

    // Resolve image paths to absolute (config may have already set these)
    {
        char resolved[512];
        if (floppy_image_path && floppy_image_path[0]) {
            if (realpath(floppy_image_path, resolved))
                snprintf(g_osd.floppy_a_path, sizeof(g_osd.floppy_a_path), "%s", resolved);
            else
                snprintf(g_osd.floppy_a_path, sizeof(g_osd.floppy_a_path), "%s", floppy_image_path);
        }
        if (ide_image_path && ide_image_path[0]) {
            if (realpath(ide_image_path, resolved))
                snprintf(g_osd.ide0_path, sizeof(g_osd.ide0_path), "%s", resolved);
            else
                snprintf(g_osd.ide0_path, sizeof(g_osd.ide0_path), "%s", ide_image_path);
        }
        if (ide1_image_path && ide1_image_path[0]) {
            if (realpath(ide1_image_path, resolved))
                snprintf(g_osd.ide1_path, sizeof(g_osd.ide1_path), "%s", resolved);
            else
                snprintf(g_osd.ide1_path, sizeof(g_osd.ide1_path), "%s", ide1_image_path);
        }
    }
    // Derive floppy_dir: from floppy path, IDE path, or default
    if (!g_osd.floppy_dir[0]) {
        const char *src = floppy_image_path && floppy_image_path[0] ? floppy_image_path :
                          ide_image_path && ide_image_path[0] ? ide_image_path : NULL;
        if (src) {
            char resolved[512];
            if (realpath(src, resolved))
                snprintf(g_osd.floppy_dir, sizeof(g_osd.floppy_dir), "%s", resolved);
            else
                snprintf(g_osd.floppy_dir, sizeof(g_osd.floppy_dir), "%s", src);
            char *sl = strrchr(g_osd.floppy_dir, '/');
            if (sl && sl != g_osd.floppy_dir) *sl = '\0';
        } else {
            snprintf(g_osd.floppy_dir, sizeof(g_osd.floppy_dir), "/home/terasic/DOS");
        }
        printf("OSD: browse root = '%s'\n", g_osd.floppy_dir);
    }
    osd_init(base);  // sets up HW regs + draws menu (does NOT zero g_osd)

    if (do_reset) {
        printf("Resetting ao486...\n");
        ctrl = *core_ctrl_reg;
        *core_ctrl_reg = ctrl | CORE_CTRL_RESET;
        usleep(100000);
        *core_ctrl_reg = ctrl & ~CORE_CTRL_RESET;
        usleep(50000);

        diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);

        if (!((diag >> 3) & 1)) {
            for (int i = 0; i < 500; i++) {
                diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);
                if ((diag >> 3) & 1) break;
                usleep(1000);
            }
        }

        if (wait_for_ao486_ready(base, "Service", 1000) != 0) {
            if (ide_drv.fp) fclose(ide_drv.fp);
            if (fdd_drv.fp) fclose(fdd_drv.fp);
            if (fdd_b_drv.fp) fclose(fdd_b_drv.fp);
            return 1;
        }

        // Re-configure everything after reset
        reconfigure_ide_and_floppy_after_reset(base, &ide_drv, &ide_drv1, &fdd_drv, &fdd_b_drv, 1);
    }

    // --- Combined polling loop ---
    // Check for any request that arrived between reconfigure and now
    {
        uint32_t pre_req = ide0_get_request(base);
        if (pre_req != IDE_REQ_IDLE)
            if (g_verbose) printf("Service: pre-loop ide0_req=%u (%s) — handling before poll loop\n",
                   pre_req, ide_request_name(pre_req));
    }

    printf("IDE+FDD+OSD service running. Ctrl+C to stop.\n");

    uint32_t ide_cmd_count = 0, ide_reset_count = 0;
    uint32_t fdd_read_count = 0, fdd_write_count = 0;
    uint32_t loop_iter = 0;
    int idle_since_cmd = 0;   // 50µs ticks since last IDE event
    int diag_done = 0;        // only print idle diagnostic once

    // Post-IDENTIFY trace: fast-poll reg5 (cmd+drv_addr) and reg7 (status)
    // to capture what the BIOS does between IDENTIFY and boot attempt.
    int trace_active = 0;
    int trace_count = 0;
    uint16_t trace_prev_r5 = 0, trace_prev_r7 = 0;
    struct floppy_log_state fdd_log = {0};

    while (ide_running) {
        // Heartbeat: print every ~5 seconds (100k iters × 50µs sleep)
        if (++loop_iter % 100000 == 0) {
            printf("POLL: iter=%u ide_cmds=%u resets=%u fdd_r=%u fdd_w=%u\n",
                   loop_iter, ide_cmd_count, ide_reset_count,
                   fdd_read_count, fdd_write_count);
        }

        keyboard_pump_events(base);
        gamepad_pump(base);

        // --- Poll OSD triggers ---
        osd_poll(&fdd_drv, &fdd_b_drv, &ide_drv, &ide_drv1);

        // --- Poll IDE ---
        uint32_t ide_req = ide0_get_request(base);
        if (ide_req != IDE_REQ_IDLE) {
            idle_since_cmd = 0;
            diag_done = 0;
        } else {
            idle_since_cmd++;
            // After 3s idle following an IDE event, dump register state (verbose only)
            if (g_verbose && (ide_cmd_count > 0 || ide_reset_count > 0) && !diag_done
                && idle_since_cmd >= 60000) {  // 60000 × 50µs = 3s
                diag_done = 1;
                uint16_t r0 = mgmt_read_reg(base, IDE0_REG(0));
                uint16_t r1 = mgmt_read_reg(base, IDE0_REG(1));
                uint16_t r2 = mgmt_read_reg(base, IDE0_REG(2));
                uint16_t r5 = mgmt_read_reg(base, IDE0_REG(5));
                uint16_t r7 = mgmt_read_reg(base, IDE0_REG(7));
                uint32_t mgmt_st = *(volatile uint32_t *)(base + MGMT_STATUS_OFF);
                printf("IDE DIAG: 3s idle after %u cmds, %u resets\n",
                       ide_cmd_count, ide_reset_count);
                printf("  reg0=%04X reg1=%04X reg2=%04X reg5=%04X reg7=%04X\n",
                       r0, r1, r2, r5, r7);
                printf("  MGMT_STATUS=%08X [wr_p=%u rd_p=%u ide0=%u ide1=%u fdd=%u]\n",
                       mgmt_st, mgmt_st & 1, (mgmt_st >> 1) & 1,
                       (mgmt_st >> 3) & 7, (mgmt_st >> 6) & 7, (mgmt_st >> 9) & 3);
                // reg7 format: {status, fast_read, last_read, irq, request[2:0], io_done, drq}
                uint8_t hw_status = (r7 >> 8) & 0xFF;
                printf("  hw_status=0x%02X [BSY=%u RDY=%u DSC=%u DRQ=%u ERR=%u] "
                       "io_wait=%s\n",
                       hw_status, (hw_status>>7)&1, (hw_status>>6)&1,
                       (hw_status>>4)&1, (hw_status>>3)&1, hw_status&1,
                       (hw_status & 0x80) ? "maybe" : "no");

                // Read back CMOS values via mgmt to verify what BIOS sees
                uint16_t cmos_12 = mgmt_read_reg(base, RTC_REG(0x12));
                uint16_t cmos_19 = mgmt_read_reg(base, RTC_REG(0x19));
                uint16_t cmos_1b = mgmt_read_reg(base, RTC_REG(0x1B));
                uint16_t cmos_1c = mgmt_read_reg(base, RTC_REG(0x1C));
                uint16_t cmos_1d = mgmt_read_reg(base, RTC_REG(0x1D));
                uint16_t cmos_23 = mgmt_read_reg(base, RTC_REG(0x23));
                uint16_t cmos_39 = mgmt_read_reg(base, RTC_REG(0x39));
                uint16_t cmos_3d = mgmt_read_reg(base, RTC_REG(0x3D));
                uint16_t cmos_38 = mgmt_read_reg(base, RTC_REG(0x38));
                uint16_t cmos_10 = mgmt_read_reg(base, RTC_REG(0x10));
                uint16_t cmos_14 = mgmt_read_reg(base, RTC_REG(0x14));
                printf("  CMOS: 0x12=%02X 0x19=%02X 0x39=%02X\n",
                       cmos_12 & 0xFF, cmos_19 & 0xFF, cmos_39 & 0xFF);
                printf("  CMOS HDD: cyl=%u hds=%u spt=%u\n",
                       (cmos_1b & 0xFF) | ((cmos_1c & 0xFF) << 8),
                       cmos_1d & 0xFF, cmos_23 & 0xFF);
                printf("  CMOS boot: 0x3D=%02X 0x38=%02X\n",
                       cmos_3d & 0xFF, cmos_38 & 0xFF);
                printf("  CMOS floppy: 0x10=%02X 0x14=%02X\n",
                       cmos_10 & 0xFF, cmos_14 & 0xFF);

                // Secondary channel (CD-ROM) state
                uint16_t sec_r5 = mgmt_read_reg(base, IDE_CH_REG(IDE_SECONDARY, 5));
                uint16_t sec_r7 = mgmt_read_reg(base, IDE_CH_REG(IDE_SECONDARY, 7));
                uint16_t sec_r0 = mgmt_read_reg(base, IDE_CH_REG(IDE_SECONDARY, 0));
                uint16_t sec_r2 = mgmt_read_reg(base, IDE_CH_REG(IDE_SECONDARY, 2));
                uint32_t sec_req = ide1_get_request(base);
                uint8_t sec_hw = (sec_r7 >> 8) & 0xFF;
                printf("  SEC: req=%u r5=%04X r7=%04X r0=%04X r2=%04X\n",
                       sec_req, sec_r5, sec_r7, sec_r0, sec_r2);
                printf("  SEC hw_status=0x%02X [BSY=%u RDY=%u DSC=%u DRQ=%u ERR=%u] state=%d\n",
                       sec_hw, (sec_hw>>7)&1, (sec_hw>>6)&1,
                       (sec_hw>>4)&1, (sec_hw>>3)&1, sec_hw&1, cdrom_state);
            }
        }
        if (ide_req == IDE_REQ_RESET) {
            ide_reset_count++;
            if (g_verbose) printf("IDE: RESET detected (#%u)\n", ide_reset_count);
            uint32_t st = *(volatile uint32_t *)(base + MGMT_STATUS_OFF);
            if (st & 3) {
                for (int i = 0; i < 2000; i++) {
                    st = *(volatile uint32_t *)(base + MGMT_STATUS_OFF);
                    if ((st & 3) == 0) break;
                    usleep(1000);
                }
            }
            if (ide_drv.fp || ide_drv1.fp) {
                mgmt_write_reg(base, IDE0_REG(6), 0x0099);   // both present always
                mgmt_write_reg(base, IDE0_REG(0), 0x0001);
                mgmt_write_reg(base, IDE0_REG(1), 0x0101);
                mgmt_write_reg(base, IDE0_REG(2), 0x0000);
                init_cmos_hdd(base, &ide_drv, &ide_drv1);
            } else {
                mgmt_write_reg(base, IDE0_REG(6), 0x0088);   // no IDE drives present
            }
            init_cmos_memory(base);
            if (fdd_drv.fp)
                configure_floppy_drive(base, &fdd_drv, 0);
            else
                mgmt_write_reg(base, FDD0_REG(0), 0);
            if (fdd_b_drv.fp)
                configure_floppy_drive(base, &fdd_b_drv, 1);
            else
                mgmt_write_reg(base, FDD1_REG(0), 0);
            init_cmos_floppy(base, &fdd_drv, &fdd_b_drv);
            osd_apply_boot_order(base);
            // Check which drive the BIOS selected before SRST.
            // If slave is selected and has no image, set cylinder=0xFFFF
            // so BIOS sees ATA_TYPE_NONE and skips IDENTIFY.
            {
                uint16_t r5 = mgmt_read_reg(base, IDE0_REG(5));
                uint8_t drv_sel = (r5 >> 4) & 1;  // bit 4 of drv_addr
                if (drv_sel == 1 && !ide_drv1.fp) {
                    mgmt_write_reg(base, IDE0_REG(2), 0xFFFF);
                    mgmt_write_reg(base, IDE0_REG(4), 0xFFFF);
                    printf("IDE: RESET with slave selected — no image, cyl=FFFF\n");
                }
            }
            // Ack with short poll intervals (10µs) to avoid consuming
            // subsequent BIOS SRSTs that should be handled as separate events
            for (int i = 0; i < 2000; i++) {
                mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY | IDE_ST_DSC);
                usleep(10);
                if (ide0_get_request(base) != IDE_REQ_RESET) break;
                usleep(10);
            }
        } else if (ide_req == IDE_REQ_NEW_CMD) {
            ide_cmd_count++;
            if (g_verbose) printf("IDE: NEW_CMD #%u\n", ide_cmd_count);
            handle_new_command(base, &ide_drv, &ide_drv1);
            // Start post-command trace after first IDENTIFY (verbose only)
            if (g_verbose && ide_cmd_count == 1 && !trace_active) {
                trace_active = 1;
                trace_count = 0;
                trace_prev_r5 = mgmt_read_reg(base, IDE0_REG(5));
                trace_prev_r7 = mgmt_read_reg(base, IDE0_REG(7));
                printf("TRACE: started — r5=%04X r7=%04X\n",
                       trace_prev_r5, trace_prev_r7);
            }
        } else if (ide_req == IDE_REQ_DATA_XFER) {
            handle_data_xfer(base);
        } else if (ide_req != IDE_REQ_IDLE) {
            printf("IDE: unknown request %u\n", ide_req);
            mgmt_write_reg(base, IDE0_REG(5), IDE_ST_DRDY);
        }

        // --- Poll secondary channel (CD-ROM) ---
        uint32_t ide1_req = ide1_get_request(base);
        if (ide1_req == IDE_REQ_RESET) {
            handle_secondary_reset(base);
        } else if (ide1_req == IDE_REQ_NEW_CMD) {
            handle_secondary_new_command(base);
        } else if (ide1_req == IDE_REQ_DATA_XFER) {
            handle_secondary_data_xfer(base);
        } else if (ide1_req != IDE_REQ_IDLE) {
            printf("CDROM: unknown request %u\n", ide1_req);
            mgmt_write_reg(base, IDE1_REG(5), IDE_ST_DRDY);
        }

        // --- Poll floppy ---
        uint32_t fdd_req = fdd0_get_request(base);
        if (fdd_req != 0) {
            if (fdd_req == 1) fdd_read_count++;
            else if (fdd_req == 2) fdd_write_count++;
            handle_floppy_request(base, &fdd_drv, &fdd_b_drv, &fdd_log);
        }

        // Post-IDENTIFY trace: fast-poll reg5/reg7 for ~3s, log changes
        if (trace_active) {
            uint16_t r5 = mgmt_read_reg(base, IDE0_REG(5));
            uint16_t r7 = mgmt_read_reg(base, IDE0_REG(7));
            if (r5 != trace_prev_r5 || r7 != trace_prev_r7) {
                // reg5 = {cmd, drv_addr}, reg7 = {status, flags}
                uint8_t cmd = (r5 >> 8) & 0xFF;
                uint8_t drv = r5 & 0xFF;
                uint8_t st = (r7 >> 8) & 0xFF;
                uint8_t req = (r7 >> 2) & 7;
                printf("TRACE[%d]: r5=%04X(cmd=%02X drv=%02X) r7=%04X(st=%02X req=%u) "
                       "was r5=%04X r7=%04X\n",
                       trace_count, r5, cmd, drv, r7, st, req,
                       trace_prev_r5, trace_prev_r7);
                trace_prev_r5 = r5;
                trace_prev_r7 = r7;
            }
            trace_count++;
            // Stop after ~60000 polls (~3s at 50µs)
            if (trace_count >= 60000) {
                printf("TRACE: ended after %d polls, final r5=%04X r7=%04X\n",
                       trace_count, trace_prev_r5, trace_prev_r7);
                trace_active = 0;
            }
        }

        // Sleep only if all are idle
        if (ide_req == IDE_REQ_IDLE && ide1_req == IDE_REQ_IDLE && fdd_req == 0)
            usleep(50);
    }

    floppy_log_flush(&fdd_log);
    printf("\nIDE+FDD stopped: %u IDE cmds, %u IDE resets, %u FDD reads, %u FDD writes.\n",
           ide_cmd_count, ide_reset_count, fdd_read_count, fdd_write_count);
    gamepad_close();
    keyboard_close_devices();
    if (ide_drv.fp) fclose(ide_drv.fp);
    if (ide_drv1.fp) fclose(ide_drv1.fp);
    if (cdrom_drv.fp) fclose(cdrom_drv.fp);
    if (fdd_drv.fp) fclose(fdd_drv.fp);
    if (fdd_b_drv.fp) fclose(fdd_b_drv.fp);
    return 0;
}

// Bochs BIOS boot device encoding (CMOS 0x3D):
//   bits [3:0] = first boot device
//   bits [7:4] = second boot device
//   device: 0=none, 1=floppy, 2=hdd, 3=cdrom
//
// rtc.v: CMOS 0x3D = {2'b00, bootcfg[3:2], 2'b00, bootcfg[1:0]}
//   bootcfg[1:0] = first boot device  = CFG0[5:4]
//   bootcfg[3:2] = second boot device = CFG0[3:2]

static const char *boot_dev_name(unsigned v)
{
    switch (v & 3) {
        case 0: return "none";
        case 1: return "floppy";
        case 2: return "hdd";
        case 3: return "cdrom";
        default: return "?";
    }
}


static int parse_on_off(const char *arg)
{
    if (strcmp(arg, "on") == 0) return 1;
    if (strcmp(arg, "off") == 0) return 0;

    fprintf(stderr, "Expected on/off, got '%s'\n", arg);
    exit(1);
}

static uint64_t parse_scaled_u64(const char *arg, const char *label)
{
    char *end = NULL;
    unsigned long long value;
    uint64_t scale = 1;

    errno = 0;
    value = strtoull(arg, &end, 0);
    if (errno != 0 || end == arg) {
        fprintf(stderr, "Invalid %s '%s'\n", label, arg);
        exit(1);
    }

    if (*end != '\0') {
        if (end[1] != '\0') {
            fprintf(stderr, "Invalid %s suffix in '%s'\n", label, arg);
            exit(1);
        }

        switch (*end) {
            case 'k':
            case 'K':
                scale = 1024ull;
                break;
            case 'm':
            case 'M':
                scale = 1024ull * 1024ull;
                break;
            case 'g':
            case 'G':
                scale = 1024ull * 1024ull * 1024ull;
                break;
            default:
                fprintf(stderr, "Invalid %s suffix in '%s'\n", label, arg);
                exit(1);
        }
    }

    if (value > UINT64_MAX / scale) {
        fprintf(stderr, "%s '%s' is too large\n", label, arg);
        exit(1);
    }

    return (uint64_t)value * scale;
}

static uint32_t parse_u32_value(const char *arg, const char *label)
{
    uint64_t value = parse_scaled_u64(arg, label);
    if (value > 0xFFFFFFFFull) {
        fprintf(stderr, "%s '%s' exceeds 32-bit range\n", label, arg);
        exit(1);
    }
    return (uint32_t)value;
}

static uint64_t parse_u64_value(const char *arg, const char *label)
{
    return parse_scaled_u64(arg, label);
}

static struct region_value parse_region(const char *arg, const char *label)
{
    const char *sep = strchr(arg, ':');
    char off_buf[64];
    size_t off_len;
    struct region_value region;

    if (sep == NULL) {
        fprintf(stderr, "Expected %s as OFFSET:SIZE, got '%s'\n", label, arg);
        exit(1);
    }

    off_len = (size_t)(sep - arg);
    if (off_len == 0 || off_len >= sizeof(off_buf)) {
        fprintf(stderr, "Invalid %s '%s'\n", label, arg);
        exit(1);
    }

    memcpy(off_buf, arg, off_len);
    off_buf[off_len] = '\0';

    region.offset = parse_u32_value(off_buf, label);
    region.size = parse_u32_value(sep + 1, label);
    return region;
}

static void usage(const char *argv0)
{
    fprintf(stderr,
        "Usage: %s [options]\n"
        "  --status                    Show bridge and LPDDR layout status\n"
        "  --reset                     Assert scaffold reset bit\n"
        "  --release                   Clear scaffold reset bit\n"
        "  --reboot                    Assert reset, wait 100ms, release (single-step reboot)\n"
        "  --mark-loaded               Set rom_loaded placeholder bit\n"
        "  --clear-loaded              Clear rom_loaded placeholder bit\n"
        "  --video=on|off              Enable or disable HDMI timing output\n"
        "  --audio=on|off              Enable or disable the silent I2S path\n"
        "  --lpddr=on|off              Enable or disable LPDDR-backed runtime mode\n"
        "  --layout-valid=on|off       Mark LPDDR descriptor table valid/invalid\n"
        "  --bios-present=on|off       Mark BIOS blob descriptor present/absent\n"
        "  --vgabios-present=on|off    Mark VGA BIOS descriptor present/absent\n"
        "  --bootblob-present=on|off   Mark generic boot blob present/absent\n"
        "  --arena-base=ADDR           LPDDR arena base physical address\n"
        "  --arena-size=SIZE           LPDDR arena size in bytes or K/M/G\n"
        "  --lowmem=OFFSET:SIZE        Conventional RAM region within arena\n"
        "  --himem=OFFSET:SIZE         Extended RAM region within arena\n"
        "  --bios=OFFSET:SIZE          BIOS payload blob within arena\n"
        "  --vgabios=OFFSET:SIZE       VGA BIOS payload blob within arena\n"
        "  --bootblob=OFFSET:SIZE      Generic boot payload blob within arena\n"
        "  --load-bios=FILE            Load BIOS file into LPDDR4B at x86 addr 0xF0000\n"
        "  --load-vgabios=FILE         Load VGA BIOS into LPDDR4B at x86 addr 0xC0000\n"
        "  --verify-bios=FILE          Read back and verify BIOS in LPDDR4B\n"
        "  --peek-lpddr=ADDR:WORDS     Dump LPDDR4B words starting at byte ADDR\n"
        "  --fb-read=X,Y,W,H          Read framebuffer rectangle (RGB565 hex dump)\n"
        "  --fb-save=X,Y,W,H,FILE     Save framebuffer rectangle as 4x-scaled PPM image\n"
        "  --ide-test                  Test IDE mgmt CDC round-trip (read IDE registers)\n"
        "  --create-floppy=PATH        Create blank 1.44MB floppy image\n"
        "  --create-hdd=SIZE_MB:PATH   Create blank HDD image (e.g. --create-hdd=504:hdd.img)\n"
        "  --service                   Run combined service loop (images from OSD config)\n"
        "  --ide-service=FILE          Run IDE service loop with disk image (blocks)\n"
        "  --ide1-service=FILE         Load second HDD as IDE slave (drive 1)\n"
        "  --floppy-service=FILE       Run floppy service loop with a floppy image\n"
        "  --ide-no-reset              Don't core-reset ao486 (use with service modes)\n"
        "  --verbose                   Enable per-command IDE/floppy logging\n"
        "  --cpu-speed=PROFILE         Set CPU speed: turbo(90M) xt(15M) at(30M) 386(56M)\n"
        "  --pll-write=ADDR:DATA       Raw PLL register write (e.g. --pll-write=0x5C:0x00800D01)\n"
        "  --pll-wr-mode=N             Write framing: 0=5byte 1=4byte 2=sentinel+5 3=sentinel+4\n"
        "  --pll-read=ADDR             Raw PLL register read (e.g. --pll-read=0x5C)\n"
        "  --watch-ud                  Poll UD decoder reg (0x378) until #UD fires\n"
        "\n"
        "Notes:\n"
        "  Descriptor offsets are relative to LPDDR4B address 0.\n"
        "  --load-bios/--load-vgabios write through the H2F bridge register loader\n"
        "  to the FPGA-only LPDDR4B (no arena-base needed).\n",
        argv0);
}

int main(int argc, char **argv)
{
    // Force unbuffered stdout so IDE debug prints appear immediately
    // (glibc uses 4KB full buffering when stdout is not a terminal)
    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);

    int want_status = 0;
    int want_reboot = 0;
    int want_smc_clear = 0;
    int want_watch_ud = 0;
    int want_cpu_speed = -1;  // -1 = not requested
    int want_pll_write = 0;
    int want_pll_read = 0;
    uint32_t pll_wr_addr = 0, pll_wr_data = 0;
    uint32_t pll_rd_addr = 0;
    int pll_wr_mode = 0;  // 0=5byte(default), 1=4byte, 2=sentinel+5, 3=sentinel+4
    int set_reset = -1;
    int set_loaded = -1;
    int set_video = -1;
    int set_audio = -1;
    int set_lpddr = -1;
    int set_layout_valid = -1;
    int set_bios_present = -1;
    int set_vgabios_present = -1;
    int set_bootblob_present = -1;
    int set_arena_base = 0;
    int set_arena_size = 0;
    int set_lowmem = 0;
    int set_himem = 0;
    int set_bios = 0;
    int set_vgabios = 0;
    int set_bootblob = 0;
    const char *load_bios_file = NULL;
    const char *load_vgabios_file = NULL;
    const char *verify_bios_file = NULL;
    int want_peek_lpddr = 0;
    uint32_t peek_lpddr_addr = 0;
    uint32_t peek_lpddr_words = 0;
    int want_fb_read = 0;
    uint32_t fb_x = 0, fb_y = 0, fb_w = 0, fb_h = 0;
    const char *fb_save_file = NULL;
    uint32_t fbs_x = 0, fbs_y = 0, fbs_w = 0, fbs_h = 0;
    int want_ide_test = 0;
    int want_service = 0;
    const char *ide_service_image = NULL;
    const char *ide1_service_image = NULL;
    const char *floppy_service_image = NULL;
    int ide_no_reset = 0;
    const char *create_floppy_path = NULL;
    const char *create_hdd_path = NULL;
    uint32_t create_hdd_mb = 0;
    uint64_t arena_base = 0;
    uint32_t arena_size = 0;
    struct region_value lowmem = {0, 0};
    struct region_value himem = {0, 0};
    struct region_value bios = {0, 0};
    struct region_value vgabios = {0, 0};
    struct region_value bootblob = {0, 0};

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--status") == 0) {
            want_status = 1;
        } else if (strcmp(argv[i], "--reset") == 0) {
            set_reset = 1;
        } else if (strcmp(argv[i], "--release") == 0) {
            set_reset = 0;
        } else if (strcmp(argv[i], "--mark-loaded") == 0) {
            set_loaded = 1;
        } else if (strcmp(argv[i], "--clear-loaded") == 0) {
            set_loaded = 0;
        } else if (strncmp(argv[i], "--video=", 8) == 0) {
            set_video = parse_on_off(argv[i] + 8);
        } else if (strncmp(argv[i], "--audio=", 8) == 0) {
            set_audio = parse_on_off(argv[i] + 8);
        } else if (strncmp(argv[i], "--lpddr=", 8) == 0) {
            set_lpddr = parse_on_off(argv[i] + 8);
        } else if (strncmp(argv[i], "--layout-valid=", 15) == 0) {
            set_layout_valid = parse_on_off(argv[i] + 15);
        } else if (strncmp(argv[i], "--bios-present=", 15) == 0) {
            set_bios_present = parse_on_off(argv[i] + 15);
        } else if (strncmp(argv[i], "--vgabios-present=", 18) == 0) {
            set_vgabios_present = parse_on_off(argv[i] + 18);
        } else if (strncmp(argv[i], "--bootblob-present=", 19) == 0) {
            set_bootblob_present = parse_on_off(argv[i] + 19);
        } else if (strncmp(argv[i], "--arena-base=", 13) == 0) {
            set_arena_base = 1;
            arena_base = parse_u64_value(argv[i] + 13, "arena base");
        } else if (strncmp(argv[i], "--arena-size=", 13) == 0) {
            set_arena_size = 1;
            arena_size = parse_u32_value(argv[i] + 13, "arena size");
        } else if (strncmp(argv[i], "--lowmem=", 9) == 0) {
            set_lowmem = 1;
            lowmem = parse_region(argv[i] + 9, "lowmem");
        } else if (strncmp(argv[i], "--himem=", 8) == 0) {
            set_himem = 1;
            himem = parse_region(argv[i] + 8, "himem");
        } else if (strncmp(argv[i], "--bios=", 7) == 0) {
            set_bios = 1;
            bios = parse_region(argv[i] + 7, "bios");
        } else if (strncmp(argv[i], "--vgabios=", 10) == 0) {
            set_vgabios = 1;
            vgabios = parse_region(argv[i] + 10, "vgabios");
        } else if (strncmp(argv[i], "--bootblob=", 11) == 0) {
            set_bootblob = 1;
            bootblob = parse_region(argv[i] + 11, "bootblob");
        } else if (strncmp(argv[i], "--load-bios=", 12) == 0) {
            load_bios_file = argv[i] + 12;
        } else if (strncmp(argv[i], "--load-vgabios=", 15) == 0) {
            load_vgabios_file = argv[i] + 15;
        } else if (strncmp(argv[i], "--verify-bios=", 14) == 0) {
            verify_bios_file = argv[i] + 14;
        } else if (strncmp(argv[i], "--peek-lpddr=", 13) == 0) {
            const char *spec = argv[i] + 13;
            const char *sep = strchr(spec, ':');
            char addr_buf[32];
            size_t addr_len;

            if (!sep) {
                fprintf(stderr, "Invalid --peek-lpddr value '%s' (expected ADDR:WORDS)\n", spec);
                return 1;
            }

            addr_len = (size_t)(sep - spec);
            if (addr_len == 0 || addr_len >= sizeof(addr_buf)) {
                fprintf(stderr, "Invalid --peek-lpddr address '%s'\n", spec);
                return 1;
            }

            memcpy(addr_buf, spec, addr_len);
            addr_buf[addr_len] = '\0';

            want_peek_lpddr = 1;
            peek_lpddr_addr = parse_u32_value(addr_buf, "peek-lpddr address");
            peek_lpddr_words = parse_u32_value(sep + 1, "peek-lpddr words");
            if (peek_lpddr_words == 0)
                peek_lpddr_words = 1;
        } else if (strncmp(argv[i], "--fb-read=", 10) == 0) {
            // --fb-read=X,Y,W,H  (all decimal)
            const char *spec = argv[i] + 10;
            if (sscanf(spec, "%u,%u,%u,%u", &fb_x, &fb_y, &fb_w, &fb_h) != 4) {
                fprintf(stderr, "Invalid --fb-read value '%s' (expected X,Y,W,H)\n", spec);
                return 1;
            }
            if (fb_w == 0 || fb_h == 0 || fb_w > 800 || fb_h > 600) {
                fprintf(stderr, "--fb-read: W/H out of range (max 800x600)\n");
                return 1;
            }
            want_fb_read = 1;
        } else if (strncmp(argv[i], "--fb-save=", 10) == 0) {
            // --fb-save=X,Y,W,H,FILE  (saves 4x-scaled PPM image)
            const char *spec = argv[i] + 10;
            int n = 0;
            if (sscanf(spec, "%u,%u,%u,%u,%n", &fbs_x, &fbs_y, &fbs_w, &fbs_h, &n) < 4 || !n || spec[n] == '\0') {
                fprintf(stderr, "Invalid --fb-save value '%s' (expected X,Y,W,H,FILE)\n", spec);
                return 1;
            }
            fb_save_file = spec + n;
            if (fbs_w == 0 || fbs_h == 0 || fbs_w > 800 || fbs_h > 600) {
                fprintf(stderr, "--fb-save: W/H out of range (max 800x600)\n");
                return 1;
            }
        } else if (strcmp(argv[i], "--ide-test") == 0) {
            want_ide_test = 1;
        } else if (strncmp(argv[i], "--create-floppy=", 16) == 0) {
            create_floppy_path = argv[i] + 16;
        } else if (strncmp(argv[i], "--create-hdd=", 13) == 0) {
            // --create-hdd=SIZE_MB:PATH  e.g. --create-hdd=504:hdd.img
            const char *spec = argv[i] + 13;
            const char *sep = strchr(spec, ':');
            if (!sep) {
                fprintf(stderr, "Usage: --create-hdd=SIZE_MB:PATH (e.g. --create-hdd=504:hdd.img)\n");
                return 1;
            }
            char mb_buf[32];
            size_t mb_len = (size_t)(sep - spec);
            if (mb_len == 0 || mb_len >= sizeof(mb_buf)) {
                fprintf(stderr, "Invalid size in --create-hdd\n");
                return 1;
            }
            memcpy(mb_buf, spec, mb_len);
            mb_buf[mb_len] = '\0';
            create_hdd_mb = (uint32_t)atoi(mb_buf);
            create_hdd_path = sep + 1;
            if (create_hdd_mb == 0 || !*create_hdd_path) {
                fprintf(stderr, "Usage: --create-hdd=SIZE_MB:PATH (e.g. --create-hdd=504:hdd.img)\n");
                return 1;
            }
        } else if (strcmp(argv[i], "--service") == 0) {
            want_service = 1;
        } else if (strncmp(argv[i], "--ide-service=", 14) == 0) {
            ide_service_image = argv[i] + 14;
        } else if (strncmp(argv[i], "--ide1-service=", 15) == 0) {
            ide1_service_image = argv[i] + 15;
        } else if (strncmp(argv[i], "--floppy-service=", 17) == 0) {
            floppy_service_image = argv[i] + 17;
        } else if (strcmp(argv[i], "--ide-no-reset") == 0) {
            ide_no_reset = 1;
        } else if (strcmp(argv[i], "--verbose") == 0) {
            g_verbose = 1;
        } else if (strcmp(argv[i], "--reboot") == 0) {
            want_reboot = 1;
        } else if (strcmp(argv[i], "--smc-clear") == 0) {
            want_smc_clear = 1;
        } else if (strncmp(argv[i], "--pll-read=", 11) == 0) {
            pll_rd_addr = (uint32_t)strtoul(argv[i] + 11, NULL, 0) & 0x1FF;
            want_pll_read = 1;
        } else if (strncmp(argv[i], "--pll-write=", 12) == 0) {
            char *spec = argv[i] + 12;
            char *colon = strchr(spec, ':');
            if (colon) {
                *colon = '\0';
                pll_wr_addr = (uint32_t)strtoul(spec, NULL, 0) & 0x1FF;
                pll_wr_data = (uint32_t)strtoul(colon + 1, NULL, 0);
                want_pll_write = 1;
            } else {
                fprintf(stderr, "Invalid --pll-write format (expected ADDR:DATA)\n");
                return 1;
            }
        } else if (strncmp(argv[i], "--pll-wr-mode=", 14) == 0) {
            pll_wr_mode = atoi(argv[i] + 14) & 0x3;
        } else if (strncmp(argv[i], "--cpu-speed=", 12) == 0) {
            const char *profile = argv[i] + 12;
            if      (strcmp(profile, "turbo") == 0 || strcmp(profile, "0") == 0) want_cpu_speed = 0;
            else if (strcmp(profile, "xt")    == 0 || strcmp(profile, "1") == 0) want_cpu_speed = 1;
            else if (strcmp(profile, "at")    == 0 || strcmp(profile, "2") == 0) want_cpu_speed = 2;
            else if (strcmp(profile, "386")   == 0 || strcmp(profile, "3") == 0) want_cpu_speed = 3;
            else if (strcmp(profile, "4") == 0) want_cpu_speed = 0;  // reserved → turbo
            else {
                fprintf(stderr, "Unknown CPU speed profile '%s'\n"
                        "  Valid: turbo(90M) xt(15M) at(30M) 386(56M)\n", profile);
                return 1;
            }
        } else if (strcmp(argv[i], "--watch-ud") == 0) {
            want_watch_ud = 1;
        } else {
            usage(argv[0]);
            return 1;
        }
    }

    if (argc == 1) {
        usage(argv[0]);
        return 1;
    }

    // Both IDE + floppy is supported via combined service loop

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        perror("open /dev/mem");
        return 1;
    }

    volatile uint8_t *base = (volatile uint8_t *)mmap(NULL, BRIDGE_SPAN,
        PROT_READ | PROT_WRITE, MAP_SHARED, fd, HPS2FPGA_BASE);
    if (base == MAP_FAILED) {
        perror("mmap");
        close(fd);
        return 1;
    }

    volatile uint32_t *core_ctrl      = (volatile uint32_t *)(base + CORE_CTRL_OFF);
    volatile uint32_t *cfg0           = (volatile uint32_t *)(base + CFG0_OFF);
    volatile uint32_t *cfg1           = (volatile uint32_t *)(base + CFG1_OFF);
    volatile uint32_t *lpddr_base_lo  = (volatile uint32_t *)(base + LPDDR_BASE_LO_OFF);
    volatile uint32_t *lpddr_base_hi  = (volatile uint32_t *)(base + LPDDR_BASE_HI_OFF);
    volatile uint32_t *lpddr_size_reg = (volatile uint32_t *)(base + LPDDR_SIZE_OFF);
    volatile uint32_t *lowmem_off_reg = (volatile uint32_t *)(base + LOWMEM_OFF_OFF);
    volatile uint32_t *lowmem_size_reg = (volatile uint32_t *)(base + LOWMEM_SIZE_OFF);
    volatile uint32_t *himem_off_reg = (volatile uint32_t *)(base + HIMEM_OFF_OFF);
    volatile uint32_t *himem_size_reg = (volatile uint32_t *)(base + HIMEM_SIZE_OFF);
    volatile uint32_t *bios_off_reg = (volatile uint32_t *)(base + BIOS_OFF_OFF);
    volatile uint32_t *bios_size_reg = (volatile uint32_t *)(base + BIOS_SIZE_OFF);
    volatile uint32_t *vgabios_off_reg = (volatile uint32_t *)(base + VGABIOS_OFF_OFF);
    volatile uint32_t *vgabios_size_reg = (volatile uint32_t *)(base + VGABIOS_SIZE_OFF);
    volatile uint32_t *bootblob_off_reg = (volatile uint32_t *)(base + BOOTBLOB_OFF_OFF);
    volatile uint32_t *bootblob_size_reg = (volatile uint32_t *)(base + BOOTBLOB_SIZE_OFF);

    uint32_t ctrl = *core_ctrl;
    uint32_t cfg = *cfg0;
    uint32_t cfg_lpddr = *cfg1;

    if (set_reset != -1) {
        if (set_reset) ctrl |= CORE_CTRL_RESET;
        else ctrl &= ~CORE_CTRL_RESET;
    }
    // Note: rom_loaded is deferred until after BIOS load + verify (it switches the EMIF mux)
    if (set_loaded != -1 && !load_bios_file && !load_vgabios_file && !verify_bios_file) {
        if (set_loaded) ctrl |= CORE_CTRL_ROM_LOADED;
        else ctrl &= ~CORE_CTRL_ROM_LOADED;
    }
    if (set_video != -1) {
        if (set_video) cfg |= CFG0_VIDEO_ENABLE;
        else cfg &= ~CFG0_VIDEO_ENABLE;
    }
    if (set_audio != -1) {
        if (set_audio) cfg |= CFG0_AUDIO_ENABLE;
        else cfg &= ~CFG0_AUDIO_ENABLE;
    }
    // Boot order is controlled exclusively by OSD (ao486.cfg)
    if (set_lpddr != -1) {
        if (set_lpddr) cfg_lpddr |= CFG1_LPDDR_ENABLE;
        else cfg_lpddr &= ~CFG1_LPDDR_ENABLE;
    }
    if (set_layout_valid != -1) {
        if (set_layout_valid) cfg_lpddr |= CFG1_LAYOUT_VALID;
        else cfg_lpddr &= ~CFG1_LAYOUT_VALID;
    }
    if (set_bios_present != -1) {
        if (set_bios_present) cfg_lpddr |= CFG1_BIOS_PRESENT;
        else cfg_lpddr &= ~CFG1_BIOS_PRESENT;
    }
    if (set_vgabios_present != -1) {
        if (set_vgabios_present) cfg_lpddr |= CFG1_VGABIOS_PRESENT;
        else cfg_lpddr &= ~CFG1_VGABIOS_PRESENT;
    }
    if (set_bootblob_present != -1) {
        if (set_bootblob_present) cfg_lpddr |= CFG1_BOOTBLOB_PRESENT;
        else cfg_lpddr &= ~CFG1_BOOTBLOB_PRESENT;
    }

    if (ctrl != *core_ctrl) *core_ctrl = ctrl;
    if (cfg != *cfg0) *cfg0 = cfg;
    if (cfg_lpddr != *cfg1) *cfg1 = cfg_lpddr;

    if (set_arena_base) {
        *lpddr_base_lo = (uint32_t)(arena_base & 0xFFFFFFFFull);
        *lpddr_base_hi = (uint32_t)(arena_base >> 32);
    }
    if (set_arena_size) {
        *lpddr_size_reg = arena_size;
    }
    if (set_lowmem) {
        *lowmem_off_reg = lowmem.offset;
        *lowmem_size_reg = lowmem.size;
    }
    if (set_himem) {
        *himem_off_reg = himem.offset;
        *himem_size_reg = himem.size;
    }
    if (set_bios) {
        *bios_off_reg = bios.offset;
        *bios_size_reg = bios.size;
    }
    if (set_vgabios) {
        *vgabios_off_reg = vgabios.offset;
        *vgabios_size_reg = vgabios.size;
    }
    if (set_bootblob) {
        *bootblob_off_reg = bootblob.offset;
        *bootblob_size_reg = bootblob.size;
    }

    // Load BIOS file into FPGA LPDDR4B via register-based loader
    if (load_bios_file) {
        uint32_t bios_file_size = 0;
        if (load_file_to_lpddr4b(base, BIOS_X86_OFFSET, load_bios_file,
                                 BIOS_MAX_SIZE, &bios_file_size) != 0) {
            munmap((void *)base, BRIDGE_SPAN);
            close(fd);
            return 1;
        }

        // Set BIOS descriptor in bridge
        *bios_off_reg = BIOS_X86_OFFSET;
        *bios_size_reg = bios_file_size;

        // Auto-set bios_present flag
        cfg_lpddr = *cfg1;
        cfg_lpddr |= CFG1_BIOS_PRESENT;
        *cfg1 = cfg_lpddr;

        printf("BIOS descriptor: offset=0x%08X size=0x%08X\n",
               BIOS_X86_OFFSET, bios_file_size);
    }

    // Load VGA BIOS file into FPGA LPDDR4B via register-based loader
    if (load_vgabios_file) {
        uint32_t vgabios_file_size = 0;
        if (load_file_to_lpddr4b(base, VGABIOS_X86_OFFSET, load_vgabios_file,
                                 VGABIOS_MAX_SIZE, &vgabios_file_size) != 0) {
            munmap((void *)base, BRIDGE_SPAN);
            close(fd);
            return 1;
        }

        // Set VGA BIOS descriptor in bridge
        *vgabios_off_reg = VGABIOS_X86_OFFSET;
        *vgabios_size_reg = vgabios_file_size;

        // Auto-set vgabios_present flag
        cfg_lpddr = *cfg1;
        cfg_lpddr |= CFG1_VGABIOS_PRESENT;
        *cfg1 = cfg_lpddr;

        printf("VGA BIOS descriptor: offset=0x%08X size=0x%08X\n",
               VGABIOS_X86_OFFSET, vgabios_file_size);
    }

    // Verify BIOS readback from LPDDR4B
    // Must be done BEFORE rom_loaded switches mux away from loader port
    if (verify_bios_file) {
        volatile uint32_t *loader_status = (volatile uint32_t *)(base + LOADER_STATUS_OFF);

        // If rom_loaded is already set, temporarily clear it so loader port is active
        uint32_t ctrl_now = *core_ctrl;
        int was_loaded = (ctrl_now & CORE_CTRL_ROM_LOADED) ? 1 : 0;
        if (was_loaded) {
            printf("Temporarily clearing rom_loaded for verify...\n");
            *core_ctrl = ctrl_now & ~CORE_CTRL_ROM_LOADED;
            usleep(10000);  // let mux settle across CDC
        }

        // Wait for EMIF calibration
        int cal_timeout = 5000;
        while (!(*loader_status & 2) && --cal_timeout > 0)
            usleep(1000);
        if (cal_timeout == 0) {
            fprintf(stderr, "EMIF calibration timeout for verify\n");
        } else {
            verify_lpddr4b(base, BIOS_X86_OFFSET, verify_bios_file, 0);
        }

        // Restore rom_loaded if it was set
        if (was_loaded) {
            ctrl_now = *core_ctrl;
            ctrl_now |= CORE_CTRL_ROM_LOADED;
            *core_ctrl = ctrl_now;
            printf("Restored rom_loaded.\n");
        }
    }

    if (want_peek_lpddr)
        dump_lpddr4b_words(base, peek_lpddr_addr, peek_lpddr_words);

    if (want_fb_read)
        dump_fb_rect(base, fb_x, fb_y, fb_w, fb_h);

    if (fb_save_file)
        save_fb_ppm(base, fbs_x, fbs_y, fbs_w, fbs_h, fb_save_file);

    // Reboot: assert reset, wait, release — single command for core restart
    if (want_reboot) {
        uint32_t ctrl_now = *core_ctrl;
        uint32_t pre_req = *(volatile uint32_t *)(base + BRIDGE_REQ_CNT_OFF);
        printf("Rebooting ao486 core (CTRL=0x%08X, bridge_req=%u before)...\n",
               ctrl_now, pre_req);
        *core_ctrl = ctrl_now | CORE_CTRL_RESET;
        usleep(100000);  // 100ms reset pulse
        *core_ctrl = ctrl_now & ~CORE_CTRL_RESET;  // release (preserves rom_loaded etc.)
        usleep(50000);   // 50ms for PLL re-lock and CDC stabilize

        // Post-reset diagnostic check
        uint32_t diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);
        uint32_t post_ctrl = *core_ctrl;
        uint32_t post_req = *(volatile uint32_t *)(base + BRIDGE_REQ_CNT_OFF);
        printf("Reboot done: CPU_DIAG=0x%03X [rst_sync=%u pll=%u rom=%u core_rst=%u] CTRL=0x%08X\n",
               diag,
               (diag >> 3) & 1,   /* ao486_rst_sync[2]: 1=reset deasserted */
               (diag >> 2) & 1,   /* ao486_pll_locked */
               (diag >> 1) & 1,   /* rom_loaded */
               (diag >> 0) & 1,   /* core_reset */
               post_ctrl);
        // Bridge req counter resets to 0 when ddram_rst propagates to AXI domain.
        // A small post_req value confirms the reset actually fired and the CPU restarted.
        printf("  bridge_req: %u before → %u after (reset clears counter)\n", pre_req, post_req);
        if (!((diag >> 3) & 1))
            fprintf(stderr, "WARNING: reset did not deassert (rst_sync=0). Core may be stuck.\n");
        if (!((diag >> 2) & 1))
            fprintf(stderr, "WARNING: PLL not locked after reboot.\n");
    }

    // IDE management CDC round-trip test
    if (want_ide_test) {
        printf("=== IDE Management CDC Test ===\n");
        uint32_t mgmt_st = *(volatile uint32_t *)(base + MGMT_STATUS_OFF);
        printf("MGMT_STATUS before: 0x%08X [wr_pend=%u rd_pend=%u]\n",
               mgmt_st, mgmt_st & 1, (mgmt_st >> 1) & 1);

        // Read IDE0 registers 0-5 via CDC
        printf("Reading IDE0 registers via mgmt CDC:\n");
        for (int reg = 0; reg <= 6; reg++) {
            uint16_t addr = 0xF000 | reg;  // 0xF0 = IDE0, lower = register
            uint16_t val = mgmt_read_reg(base, addr);
            printf("  IDE0 reg[%d] (addr=0x%04X): 0x%04X\n", reg, addr, val);
        }

        // Also read IDE0 register 15 (sector buffer pointer / status)
        uint16_t val15 = mgmt_read_reg(base, 0xF00F);
        printf("  IDE0 reg[15] (addr=0xF00F): 0x%04X\n", val15);

        // Read IDE1 register 5 for comparison
        uint16_t ide1_r5 = mgmt_read_reg(base, 0xF105);
        printf("  IDE1 reg[5] (addr=0xF105): 0x%04X\n", ide1_r5);

        mgmt_st = *(volatile uint32_t *)(base + MGMT_STATUS_OFF);
        printf("MGMT_STATUS after:  0x%08X [wr_pend=%u rd_pend=%u fdd_req=%u ide0_req=%u ide1_req=%u]\n",
               mgmt_st, mgmt_st & 1, (mgmt_st >> 1) & 1,
               (mgmt_st >> 9) & 3, (mgmt_st >> 3) & 7, (mgmt_st >> 6) & 7);
        printf("=== IDE Test Complete ===\n");
    }

    // Apply deferred rom_loaded (switches EMIF mux from loader to ao486)
    if (set_loaded != -1 && (load_bios_file || load_vgabios_file || verify_bios_file)) {
        ctrl = *core_ctrl;
        if (set_loaded) ctrl |= CORE_CTRL_ROM_LOADED;
        else ctrl &= ~CORE_CTRL_ROM_LOADED;
        *core_ctrl = ctrl;
    }

    // Create blank 1.44MB floppy image if requested
    if (create_floppy_path) {
        FILE *chk = fopen(create_floppy_path, "rb");
        if (chk) {
            fclose(chk);
            printf("Floppy image '%s' already exists, skipping\n", create_floppy_path);
        } else {
            FILE *fp = fopen(create_floppy_path, "wb");
            if (!fp) {
                fprintf(stderr, "Cannot create '%s': %s\n", create_floppy_path, strerror(errno));
                munmap((void *)base, BRIDGE_SPAN);
                close(fd);
                return 1;
            }
            uint8_t zero[512];
            memset(zero, 0, sizeof(zero));
            for (int i = 0; i < 2880; i++)  // 1.44MB = 2880 sectors
                fwrite(zero, 1, 512, fp);
            fclose(fp);
            printf("Created blank 1.44MB floppy image: %s\n", create_floppy_path);
        }
    }

    // Create blank HDD image if requested
    if (create_hdd_path) {
        uint64_t expected_bytes = (uint64_t)create_hdd_mb * 1024 * 1024;
        int need_create = 1;
        FILE *chk = fopen(create_hdd_path, "rb");
        if (chk) {
            fseek(chk, 0, SEEK_END);
            long existing_size = ftell(chk);
            fclose(chk);
            if (existing_size == (long)expected_bytes) {
                printf("HDD image '%s' already exists (%ld bytes), skipping creation.\n",
                       create_hdd_path, existing_size);
                need_create = 0;
            } else {
                printf("HDD image '%s' exists but wrong size (%ld, expected %lu). Recreating.\n",
                       create_hdd_path, existing_size, (unsigned long)expected_bytes);
            }
        }
        if (need_create) {
            uint64_t bytes = (uint64_t)create_hdd_mb * 1024 * 1024;
            printf("Creating %u MB HDD image '%s' (%lu bytes)...\n",
                   create_hdd_mb, create_hdd_path, (unsigned long)bytes);
            FILE *fp = fopen(create_hdd_path, "wb");
            if (!fp) {
                fprintf(stderr, "Cannot create '%s': %s\n", create_hdd_path, strerror(errno));
                munmap((void *)base, BRIDGE_SPAN);
                close(fd);
                return 1;
            }
            // Write zeros in 1MB chunks
            uint8_t *zeros = calloc(1, 1024 * 1024);
            if (!zeros) {
                fprintf(stderr, "Out of memory\n");
                fclose(fp);
                munmap((void *)base, BRIDGE_SPAN);
                close(fd);
                return 1;
            }
            for (uint32_t i = 0; i < create_hdd_mb; i++) {
                if (fwrite(zeros, 1, 1024 * 1024, fp) != 1024 * 1024) {
                    fprintf(stderr, "Write error at MB %u: %s\n", i, strerror(errno));
                    free(zeros);
                    fclose(fp);
                    munmap((void *)base, BRIDGE_SPAN);
                    close(fd);
                    return 1;
                }
            }
            free(zeros);
            fclose(fp);
            // Verify: reopen and check size
            FILE *vf = fopen(create_hdd_path, "rb");
            if (vf) {
                fseek(vf, 0, SEEK_END);
                long actual = ftell(vf);
                fclose(vf);
                if (actual == (long)expected_bytes) {
                    printf("HDD image created and verified: %ld bytes OK.\n", actual);
                } else {
                    fprintf(stderr, "HDD image size mismatch! Expected %lu, got %ld\n",
                            (unsigned long)expected_bytes, actual);
                    munmap((void *)base, BRIDGE_SPAN);
                    close(fd);
                    return 1;
                }
            } else {
                fprintf(stderr, "Cannot reopen '%s' for verification: %s\n",
                        create_hdd_path, strerror(errno));
                munmap((void *)base, BRIDGE_SPAN);
                close(fd);
                return 1;
            }
        }  // need_create
    }

    // Service loops (block until Ctrl+C)
    // Boot order is controlled exclusively by OSD config (ao486.cfg).
    if (want_service) {
        // Load config to get image paths, then enter combined loop
        osd_load_config();
        int rc = combined_service_loop(base, g_osd.ide0_path, g_osd.ide1_path, g_osd.floppy_a_path, 1);
        munmap((void *)base, BRIDGE_SPAN);
        close(fd);
        return rc;
    }

    if (ide_service_image) {
        int rc;
        if (floppy_service_image)
            rc = combined_service_loop(base, ide_service_image, ide1_service_image, floppy_service_image, !ide_no_reset);
        else
            rc = ide_service_loop(base, ide_service_image, !ide_no_reset);
        munmap((void *)base, BRIDGE_SPAN);
        close(fd);
        return rc;
    }

    if (floppy_service_image) {
        int rc = floppy_service_loop(base, floppy_service_image, !ide_no_reset);
        munmap((void *)base, BRIDGE_SPAN);
        close(fd);
        return rc;
    }

    if (want_cpu_speed >= 0) {
        static const char *speed_names[] = {"Turbo (90MHz)", "Slow (15MHz)", "Medium (30MHz)", "Fast (56MHz)", "Turbo (90MHz)"};
        printf("Setting CPU speed to %s (index %d)...\n", speed_names[want_cpu_speed], want_cpu_speed);
        *(volatile uint32_t *)(base + CPU_SPEED_OFF) = (uint32_t)(want_cpu_speed & 0x7);
        // Poll until reconfig completes (busy clears and ack matches)
        int timeout = 500; // 500ms max
        while (timeout-- > 0) {
            uint32_t reg = *(volatile uint32_t *)(base + CPU_SPEED_OFF);
            uint32_t ack = (reg >> 4) & 0x7;
            uint32_t busy = (reg >> 8) & 0x1;
            uint32_t locked = (reg >> 9) & 0x1;
            if (!busy && ack == (uint32_t)want_cpu_speed && locked) {
                uint32_t rate = *(volatile uint32_t *)(base + CPU_CLK_RATE_OFF) & 0x0FFFFFFF;
                printf("CPU speed set: %u MHz (locked=%u)\n", rate / 1000000, locked);
                break;
            }
            usleep(1000);
        }
        if (timeout <= 0) {
            uint32_t reg = *(volatile uint32_t *)(base + CPU_SPEED_OFF);
            fprintf(stderr, "CPU speed change timeout! reg=0x%08X\n", reg);
        }
    }

    if (want_pll_read) {
        printf("WARNING: PLL raw interface is dormant (FSM replaced by bus throttle governor)\n");
        printf("PLL raw read: addr=0x%03X\n", pll_rd_addr);
        *(volatile uint32_t *)(base + PLL_RAW_ADDR_OFF) = pll_rd_addr;
        usleep(1000);
        *(volatile uint32_t *)(base + PLL_RAW_RD_TRIG_OFF) = 1;
        usleep(10000);  // wait for full 16-cycle read + CDC
        // Read all 4 stream registers (16 bytes total)
        uint32_t r0 = *(volatile uint32_t *)(base + PLL_STREAM_0_OFF);  // cycles 0-3
        uint32_t r1 = *(volatile uint32_t *)(base + PLL_STREAM_1_OFF);  // cycles 4-7
        uint32_t r2 = *(volatile uint32_t *)(base + PLL_STREAM_2_OFF);  // cycles 8-11
        uint32_t r3 = *(volatile uint32_t *)(base + PLL_STREAM_3_OFF);  // cycles 12-15
        printf("  Stream: ");
        uint32_t regs[] = {r0, r1, r2, r3};
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                printf("[%2d]=0x%02X ", i*4+j, (regs[i] >> (j*8)) & 0xFF);
        printf("\n");
    }

    if (want_pll_write) {
        printf("WARNING: PLL raw interface is dormant (FSM replaced by bus throttle governor)\n");
        printf("PLL raw write: addr=0x%03X data=0x%08X mode=%d\n", pll_wr_addr, pll_wr_data, pll_wr_mode);
        // Addr register: [8:0]=address, [10:9]=wr_mode
        uint32_t addr_with_mode = (pll_wr_addr & 0x1FF) | ((uint32_t)(pll_wr_mode & 0x3) << 9);
        *(volatile uint32_t *)(base + PLL_RAW_ADDR_OFF) = addr_with_mode;
        *(volatile uint32_t *)(base + PLL_RAW_DATA_OFF) = pll_wr_data;
        usleep(1000);
        *(volatile uint32_t *)(base + PLL_RAW_WR_TRIG_OFF) = 1;  // trigger write
        usleep(5000);
        uint32_t spd = *(volatile uint32_t *)(base + CPU_SPEED_OFF);
        uint8_t locked = (spd >> 9) & 0x01;
        uint8_t busy = (spd >> 8) & 0x01;
        // Read write-path debug registers
        uint32_t wr_info = *(volatile uint32_t *)(base + PLL_DBG_WR_INFO_OFF);
        uint32_t wr_lo   = *(volatile uint32_t *)(base + PLL_DBG_WR_DATA_LO_OFF);
        uint32_t wr_hi   = *(volatile uint32_t *)(base + PLL_DBG_WR_DATA_HI_OFF);
        uint32_t d_addr  = wr_info & 0x1FF;
        uint32_t d_count = (wr_info >> 20) & 0xF;
        uint32_t d_mode  = (wr_info >> 24) & 0x3;
        printf("  Result: busy=%u locked=%u\n", busy, locked);
        printf("  WR_DBG: addr=0x%03X mode=%u count=%u bytes=[",
               d_addr, d_mode, d_count);
        uint8_t bytes[6];
        bytes[0] = wr_lo & 0xFF;
        bytes[1] = (wr_lo >> 8) & 0xFF;
        bytes[2] = (wr_lo >> 16) & 0xFF;
        bytes[3] = (wr_lo >> 24) & 0xFF;
        bytes[4] = wr_hi & 0xFF;
        bytes[5] = (wr_hi >> 8) & 0xFF;
        for (uint32_t b = 0; b < d_count && b < 6; b++)
            printf("%s0x%02X", b ? " " : "", bytes[b]);
        printf("]\n");
    }

    if (want_smc_clear) {
        *(volatile uint32_t *)(base + SMC_DEBUG_OFF) = 0x1;
        printf("SMC_DEBUG counters cleared.\n");
    }

    if (want_status || (argc > 1 && !want_pll_read && !want_pll_write)) {
        uint32_t core_id = *(volatile uint32_t *)(base + CORE_ID_OFF);
        uint32_t abi = *(volatile uint32_t *)(base + ABI_VERSION_OFF);
        uint32_t status = *(volatile uint32_t *)(base + CORE_STATUS_OFF);
        uint32_t caps = *(volatile uint32_t *)(base + CORE_CAPS_OFF);
        uint32_t video = *(volatile uint32_t *)(base + VIDEO_STATUS_OFF);
        uint32_t echo = *(volatile uint32_t *)(base + CONFIG_ECHO_OFF);
        uint32_t flags = *(volatile uint32_t *)(base + LPDDR_FLAGS_OFF);
        uint32_t mem_status = *(volatile uint32_t *)(base + MEM_STATUS_OFF);
        uint32_t mem_error = *(volatile uint32_t *)(base + MEM_ERROR_OFF);
        uint32_t mem_service_status = *(volatile uint32_t *)(base + MEM_SERVICE_STATUS_OFF);
        uint32_t mem_req_count = *(volatile uint32_t *)(base + MEM_REQ_COUNT_OFF);
        uint32_t mem_cpl_count = *(volatile uint32_t *)(base + MEM_CPL_COUNT_OFF);
        uint32_t mem_svc_error_count = *(volatile uint32_t *)(base + MEM_SVC_ERR_OFF);
        uint64_t arena_base_now =
            ((uint64_t)*(volatile uint32_t *)(base + LPDDR_BASE_HI_OFF) << 32) |
            (uint64_t)*(volatile uint32_t *)(base + LPDDR_BASE_LO_OFF);
        uint32_t arena_size_now = *(volatile uint32_t *)(base + LPDDR_SIZE_OFF);
        uint32_t lowmem_off = *(volatile uint32_t *)(base + LOWMEM_OFF_OFF);
        uint32_t lowmem_size_now = *(volatile uint32_t *)(base + LOWMEM_SIZE_OFF);
        uint32_t himem_off = *(volatile uint32_t *)(base + HIMEM_OFF_OFF);
        uint32_t himem_size_now = *(volatile uint32_t *)(base + HIMEM_SIZE_OFF);
        uint32_t bios_off = *(volatile uint32_t *)(base + BIOS_OFF_OFF);
        uint32_t bios_size_now = *(volatile uint32_t *)(base + BIOS_SIZE_OFF);
        uint32_t vgabios_off = *(volatile uint32_t *)(base + VGABIOS_OFF_OFF);
        uint32_t vgabios_size_now = *(volatile uint32_t *)(base + VGABIOS_SIZE_OFF);
        uint32_t bootblob_off = *(volatile uint32_t *)(base + BOOTBLOB_OFF_OFF);
        uint32_t bootblob_size_now = *(volatile uint32_t *)(base + BOOTBLOB_SIZE_OFF);
        uint64_t lowmem_abs =
            ((uint64_t)*(volatile uint32_t *)(base + LOWMEM_ABS_HI_OFF) << 32) |
            (uint64_t)*(volatile uint32_t *)(base + LOWMEM_ABS_LO_OFF);
        uint64_t himem_abs =
            ((uint64_t)*(volatile uint32_t *)(base + HIMEM_ABS_HI_OFF) << 32) |
            (uint64_t)*(volatile uint32_t *)(base + HIMEM_ABS_LO_OFF);
        uint64_t bios_abs =
            ((uint64_t)*(volatile uint32_t *)(base + BIOS_ABS_HI_OFF) << 32) |
            (uint64_t)*(volatile uint32_t *)(base + BIOS_ABS_LO_OFF);
        uint64_t vgabios_abs =
            ((uint64_t)*(volatile uint32_t *)(base + VGABIOS_ABS_HI_OFF) << 32) |
            (uint64_t)*(volatile uint32_t *)(base + VGABIOS_ABS_LO_OFF);
        uint64_t bootblob_abs =
            ((uint64_t)*(volatile uint32_t *)(base + BOOTBLOB_ABS_HI_OFF) << 32) |
            (uint64_t)*(volatile uint32_t *)(base + BOOTBLOB_ABS_LO_OFF);
        uint32_t frames = *(volatile uint32_t *)(base + FRAME_CNT_OFF);
        uint32_t audio = *(volatile uint32_t *)(base + AUDIO_CNT_OFF);
        uint32_t bridge_req = *(volatile uint32_t *)(base + BRIDGE_REQ_CNT_OFF);
        uint32_t bridge_done = *(volatile uint32_t *)(base + BRIDGE_DONE_CNT_OFF);
        uint32_t bridge_state = *(volatile uint32_t *)(base + BRIDGE_STATE_OFF);
        uint32_t cpu_diag = *(volatile uint32_t *)(base + CPU_RESET_DIAG_OFF);
        uint32_t cpu_rd = *(volatile uint32_t *)(base + CPU_RD_CNT_OFF);
        uint32_t cpu_we = *(volatile uint32_t *)(base + CPU_WE_CNT_OFF);
        uint32_t cpu_first = *(volatile uint32_t *)(base + CPU_FIRST_ADDR_OFF);
        uint32_t cpu_pipe = *(volatile uint32_t *)(base + CPU_PIPELINE_OFF);
        uint32_t kbd_status = *(volatile uint32_t *)(base + KBD_STATUS_OFF);

        printf("=== ao486 Scaffold Status ===\n");
        printf("CORE_ID:      0x%08X\n", core_id);
        printf("ABI_VERSION:  0x%08X%s\n", abi, (abi == 0x205) ? "" : " *** MISMATCH (expect 0x205) ***");
        printf("CORE_STATUS:  0x%08X\n", status);
        printf("CORE_CAPS:    0x%08X\n", caps);
        printf("CORE_CTRL:    0x%08X\n", ctrl);
        printf("CFG0:         0x%08X\n", cfg);
        printf("CFG1:         0x%08X\n", cfg_lpddr);
        printf("VIDEO_STATUS: 0x%08X\n", video);
        printf("CFG_ECHO:     0x%08X\n", echo);
        printf("KBD_STATUS:   0x%08X [full=%u]\n", kbd_status, kbd_status & 1);
        printf("LPDDR_FLAGS:  0x%08X\n", flags);
        printf("MEM_STATUS:   0x%08X\n", mem_status);
        printf("MEM_ERROR:    0x%08X\n", mem_error);
        printf("MEM_SVC:      0x%08X\n", mem_service_status);
        printf("MEM_REQ_CNT:  %u\n", mem_req_count);
        printf("MEM_CPL_CNT:  %u\n", mem_cpl_count);
        printf("MEM_SVC_ERR:  %u\n", mem_svc_error_count);
        printf("FRAME_CNT:    %u\n", frames);
        printf("AUDIO_CNT:    %u\n", audio);
        uint32_t loader_st = *(volatile uint32_t *)(base + LOADER_STATUS_OFF);
        printf("LOADER_ST:    0x%02X [wr_pend=%u cal=%u rd_pend=%u suppress=%u test=%u state=%u]\n",
               loader_st,
               loader_st & 1,           /* bit 0: wr_pending */
               (loader_st >> 1) & 1,    /* bit 1: emif_cal_done */
               (loader_st >> 2) & 1,    /* bit 2: rd_pending */
               (loader_st >> 3) & 1,    /* bit 3: suppress_sticky (read-to-clear) */
               (loader_st >> 7) & 1,    /* bit 7: test_passed */
               (loader_st >> 4) & 7);   /* bits 6:4: loader FSM state */
        uint32_t arb_grant = *(volatile uint32_t *)(base + ARB_GRANT_OFF);
        uint32_t arb_wr = arb_grant & 3;
        uint32_t arb_rd = (arb_grant >> 2) & 3;
        static const char *grant_str[] = {"idle", "CPU", "VGA", "??"};
        printf("BRIDGE_REQ:   %u\n", bridge_req);
        printf("BRIDGE_DONE:  %u\n", bridge_done);
        printf("BRIDGE_STATE: %u  ARB_WR: %s(%u) ARB_RD: %s(%u)\n",
               bridge_state, grant_str[arb_wr], arb_wr, grant_str[arb_rd], arb_rd);
        printf("CPU_DIAG:     0x%03X [rst_sync=%u pll=%u rom=%u core_rst=%u busy=%u rd_seen=%u]\n",
               cpu_diag,
               (cpu_diag >> 3) & 1,   /* ao486_rst_sync[2]: 1=reset deasserted */
               (cpu_diag >> 2) & 1,   /* ao486_pll_locked */
               (cpu_diag >> 1) & 1,   /* rom_loaded */
               (cpu_diag >> 0) & 1,   /* core_reset (0=not held) */
               (cpu_diag >> 6) & 1,   /* ddram_busy (1=bridge holding L2) */
               (cpu_diag >> 7) & 1);  /* first_rd_seen */
        printf("CPU_RD_CNT:   ~%u (async)\n", cpu_rd);
        printf("CPU_WE_CNT:   ~%u (async)\n", cpu_we);
        printf("CPU_1ST_ADDR: 0x%08X (byte: 0x%08X)\n", cpu_first, cpu_first << 3);
        printf("CPU_PIPE:     0x%06X [avalon=%u l1=%u icache=%u prefetch=%u]\n",
               cpu_pipe,
               (cpu_pipe >> 0) & 7,   /* avalon_mem state: 0=IDLE,1=WR,2=RD,3=RDCODE,4=WRDMA,5=RDDMA */
               (cpu_pipe >> 3) & 7,   /* L1 icache state: 0=START,1=IDLE,2=WRONE,3=RDONE,4=FILL,5=RDOUT */
               (cpu_pipe >> 6) & 1,   /* icache.v state: 0=IDLE,1=READ */
               (cpu_pipe >> 7) & 3);  /* prefetch_control: 0=TLB_REQ,1=ICACHE */
        printf("  tlbcode_req=%u tlbcode_do=%u pr_reset=%u icacheread=%u pf_len=%u fifo_used=%u\n",
               (cpu_pipe >> 9) & 1,    /* tlbcoderequest_do */
               (cpu_pipe >> 10) & 1,   /* tlbcode_do */
               (cpu_pipe >> 11) & 1,   /* pr_reset | reset_prefetch */
               (cpu_pipe >> 12) & 1,   /* icacheread_do */
               (cpu_pipe >> 13) & 0x1F, /* prefetch_length [4:0] */
               (cpu_pipe >> 18) & 0x1F); /* prefetchfifo_used [4:0] */

        uint32_t pf_det = *(volatile uint32_t *)(base + CPU_PF_DETAIL_OFF);
        printf("PF_DETAIL:    0x%08X [pr_rst=%u rst_pf=%u pf_do=%u lim0=%u lim_dec=%u rst_seen=%u rst_n=%u]\n",
               pf_det,
               (pf_det >> 0) & 1,   /* sticky: pr_reset fired */
               (pf_det >> 1) & 1,   /* sticky: reset_prefetch fired */
               (pf_det >> 2) & 1,   /* sticky: prefetched_do fired */
               (pf_det >> 3) & 1,   /* sticky: limit zeroed by pr/reset */
               (pf_det >> 4) & 1,   /* sticky: limit decremented */
               (pf_det >> 5) & 1,   /* sticky: rst_n sampled as 0 (sync reset ran) */
               (pf_det >> 6) & 1);  /* live: rst_n current value */
        printf("  capt_cs_lim=0x%02X capt_eip=0x%02X cur_limit=0x%02X\n",
               (pf_det >> 8) & 0xFF,  /* cs_limit[7:0] at last pr_reset */
               (pf_det >> 16) & 0xFF, /* prefetch_eip[7:0] at last pr_reset */
               (pf_det >> 24) & 0xFF); /* limit[7:0] current */

        uint32_t vga_cap = *(volatile uint32_t *)(base + VGA_CAPTURE_OFF);
        printf("VGA_CAPTURE:  0x%08X [ovf_ever=%u pub_err=%u cpl_pend=%u cpl_sel=%u q_hi=%u pub=%u wr=%u wr_y=%u]\n",
               vga_cap,
               (vga_cap >> 31) & 1,
               (vga_cap >> 30) & 1,
               (vga_cap >> 29) & 1,
               (vga_cap >> 28) & 1,
               (vga_cap >> 24) & 0xF,
               (vga_cap >> 23) & 1,
               (vga_cap >> 22) & 1,
               (vga_cap >> 6) & 0x3FF);

        uint32_t vga_eng = *(volatile uint32_t *)(base + VGA_ENGINE_OFF);
        printf("VGA_ENGINE:   0x%08X [ce_vid=%u vga_ce=%u hs_chg=%u vs_chg=%u blk_n=%u io_wr=%u]\n",
               vga_eng,
               (vga_eng >> 0) & 1, (vga_eng >> 1) & 1,
               (vga_eng >> 2) & 1, (vga_eng >> 3) & 1,
               (vga_eng >> 4) & 1, (vga_eng >> 5) & 1);
        printf("  crtc_tim_en=%u gen_hs=%u gen_vs=%u scr_dis=%u hs=%u vs=%u blk_n=%u ce_reg=%u\n",
               (vga_eng >> 6) & 1,   /* crtc_timing_enable */
               (vga_eng >> 7) & 1,   /* general_hsync */
               (vga_eng >> 8) & 1,   /* general_vsync */
               (vga_eng >> 9) & 1,   /* seq_screen_disable */
               (vga_eng >> 10) & 1,  /* vga_horiz_sync */
               (vga_eng >> 11) & 1,  /* vga_vert_sync */
               (vga_eng >> 12) & 1,  /* vga_blank_n */
               (vga_eng >> 13) & 1); /* ce_video_reg */
        printf("  horiz_cnt=%u vert_cnt=%u\n",
               (vga_eng >> 16) & 0x1FF,  /* horiz_cnt[8:0] */
               (vga_eng >> 25) & 0x7F);  /* vert_cnt[6:0] */

        uint32_t mgmt_st = *(volatile uint32_t *)(base + MGMT_STATUS_OFF);
        uint32_t fdd_req = (mgmt_st >> 9) & 3;
        uint32_t ide0_req = (mgmt_st >> 3) & 7;
        uint32_t ide1_req = (mgmt_st >> 6) & 7;
        uint32_t fdd_dbg = *(volatile uint32_t *)(base + FDD_DEBUG_OFF);
        uint32_t dma_dbg = *(volatile uint32_t *)(base + DMA_DEBUG_OFF);
        uint32_t dma_cur = *(volatile uint32_t *)(base + DMA_CUR_OFF);
        uint32_t dma_base = *(volatile uint32_t *)(base + DMA_BASE_OFF);
        uint32_t dma_cfg = *(volatile uint32_t *)(base + DMA_CFG_OFF);
        uint32_t dma_trace0 = *(volatile uint32_t *)(base + DMA_TRACE0_OFF);
        uint32_t dma_trace1 = *(volatile uint32_t *)(base + DMA_TRACE1_OFF);
        uint32_t dma_trace2 = *(volatile uint32_t *)(base + DMA_TRACE2_OFF);
        uint32_t dma_trace3 = *(volatile uint32_t *)(base + DMA_TRACE3_OFF);
        printf("IDE_MGMT:     0x%08X [wr_pend=%u rd_pend=%u fdd_req=%u(%s) ide0_req=%u(%s) ide1_req=%u(%s)]\n",
               mgmt_st,
               mgmt_st & 1,
               (mgmt_st >> 1) & 1,
               fdd_req, fdd_request_name(fdd_req),
               ide0_req, ide_request_name(ide0_req),
               ide1_req, ide_request_name(ide1_req));
        printf("FDD_DEBUG:    0x%08X [fifo=%u full=%u empty=%u to_cpu=%u ready=%u busy=%u irq=%u tc=%u ack=%u req=%u ndma=%u cmd=0x%02X]\n",
               fdd_dbg,
               (fdd_dbg >> 18) & 0x3FF,
               (fdd_dbg >> 17) & 1,
               (fdd_dbg >> 16) & 1,
               (fdd_dbg >> 15) & 1,
               (fdd_dbg >> 14) & 1,
               (fdd_dbg >> 13) & 1,
               (fdd_dbg >> 12) & 1,
               (fdd_dbg >> 11) & 1,
               (fdd_dbg >> 10) & 1,
               (fdd_dbg >> 9) & 1,
               (fdd_dbg >> 8) & 1,
               fdd_dbg & 0xFF);
        printf("DMA2_DEBUG:   0x%08X [page=0x%02X addr=0x%04X dis=%u busy2=%u mem_wr=%u mem_rd=%u wait=%u req=%u ack=%u tc=%u]\n",
               dma_dbg,
               (dma_dbg >> 24) & 0xFF,
               (dma_dbg >> 8) & 0xFFFF,
               (dma_dbg >> 7) & 1,
               (dma_dbg >> 6) & 1,
               (dma_dbg >> 5) & 1,
               (dma_dbg >> 4) & 1,
               (dma_dbg >> 3) & 1,
               (dma_dbg >> 2) & 1,
               (dma_dbg >> 1) & 1,
               dma_dbg & 1);
        printf("DMA2_CUR:     0x%08X [addr=0x%04X count=0x%04X]\n",
               dma_cur,
               (dma_cur >> 16) & 0xFFFF,
               dma_cur & 0xFFFF);
        printf("DMA2_BASE:    0x%08X [addr=0x%04X count=0x%04X]\n",
               dma_base,
               (dma_base >> 16) & 0xFFFF,
               dma_base & 0xFFFF);
        printf("DMA2_CFG:     0x%08X [page=0x%02X pending=0x%X mask=0x%X ff=%u dis=%u busy2=%u auto=%u dec=%u xfer=%u state=%u req=%u ack=%u tc=%u wait=%u mem_rd=%u mem_wr=%u]\n",
               dma_cfg,
               (dma_cfg >> 24) & 0xFF,
               (dma_cfg >> 20) & 0xF,
               (dma_cfg >> 16) & 0xF,
               (dma_cfg >> 15) & 1,
               (dma_cfg >> 14) & 1,
               (dma_cfg >> 13) & 1,
               (dma_cfg >> 12) & 1,
               (dma_cfg >> 11) & 1,
               (dma_cfg >> 9) & 0x3,
               (dma_cfg >> 6) & 0x7,
               (dma_cfg >> 5) & 1,
               (dma_cfg >> 4) & 1,
               (dma_cfg >> 3) & 1,
               (dma_cfg >> 2) & 1,
               (dma_cfg >> 1) & 1,
               dma_cfg & 1);
        printf("DMA2_TRACE0:  0x%08X [(a6=0x%02X d6=0x%02X) (a7=0x%02X d7=0x%02X)]\n",
               dma_trace0,
               (dma_trace0 >> 8) & 0xFF,
               dma_trace0 & 0xFF,
               (dma_trace0 >> 24) & 0xFF,
               (dma_trace0 >> 16) & 0xFF);
        printf("DMA2_TRACE1:  0x%08X [(a4=0x%02X d4=0x%02X) (a5=0x%02X d5=0x%02X)]\n",
               dma_trace1,
               (dma_trace1 >> 8) & 0xFF,
               dma_trace1 & 0xFF,
               (dma_trace1 >> 24) & 0xFF,
               (dma_trace1 >> 16) & 0xFF);
        printf("DMA2_TRACE2:  0x%08X [(a2=0x%02X d2=0x%02X) (a3=0x%02X d3=0x%02X)]\n",
               dma_trace2,
               (dma_trace2 >> 8) & 0xFF,
               dma_trace2 & 0xFF,
               (dma_trace2 >> 24) & 0xFF,
               (dma_trace2 >> 16) & 0xFF);
        printf("DMA2_TRACE3:  0x%08X [(a0=0x%02X d0=0x%02X) (a1=0x%02X d1=0x%02X)]\n",
               dma_trace3,
               (dma_trace3 >> 8) & 0xFF,
               dma_trace3 & 0xFF,
               (dma_trace3 >> 24) & 0xFF,
               (dma_trace3 >> 16) & 0xFF);
        uint32_t dma1_dbg = *(volatile uint32_t *)(base + DMA1_DEBUG_OFF);
        uint32_t dma1_cur = *(volatile uint32_t *)(base + DMA1_CUR_OFF);
        uint32_t dma1_base = *(volatile uint32_t *)(base + DMA1_BASE_OFF);
        uint32_t dma1_cfg = *(volatile uint32_t *)(base + DMA1_CFG_OFF);
        printf("DMA1_DEBUG:   0x%08X [page=0x%02X addr=0x%04X dis=%u busy1=%u mem_wr=%u mem_rd=%u wait=%u req=%u ack=%u tc=%u]\n",
               dma1_dbg,
               (dma1_dbg >> 24) & 0xFF,
               (dma1_dbg >> 8) & 0xFFFF,
               (dma1_dbg >> 7) & 1,
               (dma1_dbg >> 6) & 1,
               (dma1_dbg >> 5) & 1,
               (dma1_dbg >> 4) & 1,
               (dma1_dbg >> 3) & 1,
               (dma1_dbg >> 2) & 1,
               (dma1_dbg >> 1) & 1,
               dma1_dbg & 1);
        printf("DMA1_CUR:     0x%08X [addr=0x%04X count=0x%04X]\n",
               dma1_cur,
               (dma1_cur >> 16) & 0xFFFF,
               dma1_cur & 0xFFFF);
        printf("DMA1_BASE:    0x%08X [addr=0x%04X count=0x%04X]\n",
               dma1_base,
               (dma1_base >> 16) & 0xFFFF,
               dma1_base & 0xFFFF);
        printf("DMA1_CFG:     0x%08X [page=0x%02X pending=0x%X mask=0x%X ff=%u dis=%u busy1=%u auto=%u dec=%u xfer=%u state=%u req=%u ack=%u tc=%u wait=%u mem_rd=%u mem_wr=%u]\n",
               dma1_cfg,
               (dma1_cfg >> 24) & 0xFF,
               (dma1_cfg >> 20) & 0xF,
               (dma1_cfg >> 16) & 0xF,
               (dma1_cfg >> 15) & 1,
               (dma1_cfg >> 14) & 1,
               (dma1_cfg >> 13) & 1,
               (dma1_cfg >> 12) & 1,
               (dma1_cfg >> 11) & 1,
               (dma1_cfg >> 9) & 0x3,
               (dma1_cfg >> 6) & 0x7,
               (dma1_cfg >> 5) & 1,
               (dma1_cfg >> 4) & 1,
               (dma1_cfg >> 3) & 1,
               (dma1_cfg >> 2) & 1,
               (dma1_cfg >> 1) & 1,
               dma1_cfg & 1);
        uint32_t dsp_st = *(volatile uint32_t *)(base + DSP_STATE_OFF);
        uint32_t dsp_dm = *(volatile uint32_t *)(base + DSP_DMA_OFF);
        printf("DSP_STATE:    0x%08X [in_prog=%u pause=%u spk_on=%u irq8=%u irq16=%u req8=%u req16=%u ack=%u wait=0x%02X period=0x%02X cmd=%u autoinit=%u is_input=%u wbuf_busy=%u]\n",
               dsp_st,
               (dsp_st >> 31) & 1,
               (dsp_st >> 30) & 1,
               (dsp_st >> 29) & 1,
               (dsp_st >> 28) & 1,
               (dsp_st >> 27) & 1,
               (dsp_st >> 26) & 1,
               (dsp_st >> 25) & 1,
               (dsp_st >> 24) & 1,
               (dsp_st >> 16) & 0xFF,
               (dsp_st >> 8) & 0xFF,
               (dsp_st >> 3) & 0x1F,
               (dsp_st >> 2) & 1,
               (dsp_st >> 1) & 1,
               dsp_st & 1);
        printf("DSP_DMA:      0x%08X [dma_left=%u (0x%05X) last_cmd=0x%02X]\n",
               dsp_dm,
               (dsp_dm >> 15) & 0x1FFFF,
               (dsp_dm >> 15) & 0x1FFFF,
               dsp_dm & 0xFF);
        uint32_t scl = *(volatile uint32_t *)(base + SCALER_STATE_OFF);
        printf("SCALER:       0x%08X [scratch=%u commits=%u timeout=%u stale_frame=%u dim_ever=%u fchg_ever=%u disp_sel=%u pub_sel=%u valid=%u cur_ok=%u rot_pend=%u frame_pend=%u]\n",
               scl,
               (scl >> 31) & 1,
               (scl >> 24) & 0x7F,
               (scl >> 16) & 0xFF,
               (scl >> 8) & 0xFF,
               (scl >> 7) & 1,
               (scl >> 6) & 1,
               (scl >> 5) & 1,
               (scl >> 4) & 1,
               (scl >> 3) & 1,
               (scl >> 2) & 1,
               (scl >> 1) & 1,
               scl & 1);
        uint32_t cpu_spd = *(volatile uint32_t *)(base + CPU_SPEED_OFF);
        uint32_t cpu_rate = *(volatile uint32_t *)(base + CPU_CLK_RATE_OFF) & 0x0FFFFFFF;
        {
            static const char *names[] = {"Turbo","Slow","Medium","Fast","Turbo","Turbo","Turbo","Turbo"};
            printf("CPU_SPEED:    req=%u ack=%u busy=%u locked=%u => %s (%u MHz)\n",
                   cpu_spd & 7, (cpu_spd >> 4) & 7, (cpu_spd >> 8) & 1, (cpu_spd >> 9) & 1,
                   names[cpu_spd & 7], cpu_rate / 1000000);
        }
        {
            uint32_t vid_mode = *(volatile uint32_t *)(base + VIDEO_MODE_OFF);
            const char *vnames[] = {"720p", "1080p", "1600x1200", "1920x1440"};
            printf("VIDEO_MODE:   %u => %s\n", vid_mode & 3, vnames[vid_mode & 3]);
        }
        uint32_t smc_dbg = *(volatile uint32_t *)(base + SMC_DEBUG_OFF);
        printf("SMC_DEBUG:    0x%08X [snoop_hit=%u snoop_req=%u pr_reset=%u]\n",
               smc_dbg,
               (smc_dbg >> 22) & 0x3FF,
               (smc_dbg >> 11) & 0x7FF,
               smc_dbg & 0x7FF);
        uint32_t ud_dec = *(volatile uint32_t *)(base + UD_DECODER_OFF);
        printf("UD_DECODER:   0x%08X [bytes=%02X %02X %02X %02X]\n",
               ud_dec,
               ud_dec & 0xFF,
               (ud_dec >> 8) & 0xFF,
               (ud_dec >> 16) & 0xFF,
               (ud_dec >> 24) & 0xFF);
        uint32_t exc_last = *(volatile uint32_t *)(base + EXC_LAST_OFF);
        printf("EXC_LAST:     0x%08X [vec=0x%02X eip=0x%06X]\n",
               exc_last, (exc_last >> 24) & 0xFF, exc_last & 0x00FFFFFF);
        uint32_t b04f0 = *(volatile uint32_t *)(base + BRANCH_04F0_OFF);
        printf("BRANCH_04F0:  0x%08X [src=0x%04X tgt=0x%04X]\n",
               b04f0, (b04f0 >> 16) & 0xFFFF, b04f0 & 0xFFFF);
        uint32_t last_br = *(volatile uint32_t *)(base + LAST_BRANCH_OFF);
        printf("LAST_BRANCH:  0x%08X [src=0x%04X tgt=0x%04X]\n",
               last_br, (last_br >> 16) & 0xFFFF, last_br & 0xFFFF);

        printf("  reset=%u rom_loaded=%u video=%u audio=%u boot=%s,%s\n",
               (ctrl >> 0) & 1,
               (ctrl >> 1) & 1,
               (cfg >> 0) & 1,
               (cfg >> 1) & 1,
               boot_dev_name((cfg >> CFG0_FLOPPY_SHIFT) & 3),
               boot_dev_name((cfg >> CFG0_BOOT_SHIFT) & 3));
        printf("  ready=%u hdmi_ready=%u lpddr_enable=%u layout_valid=%u\n",
               (status >> 0) & 1,
               (status >> 2) & 1,
               (cfg_lpddr & CFG1_LPDDR_ENABLE) ? 1 : 0,
               (cfg_lpddr & CFG1_LAYOUT_VALID) ? 1 : 0);
        printf("  bios_present=%u vgabios_present=%u bootblob_present=%u\n",
               (cfg_lpddr & CFG1_BIOS_PRESENT) ? 1 : 0,
               (cfg_lpddr & CFG1_VGABIOS_PRESENT) ? 1 : 0,
               (cfg_lpddr & CFG1_BOOTBLOB_PRESENT) ? 1 : 0);
        printf("  mem_frontend_ready=%u bridge_exposed=%u mem_service_ready=%u\n",
               (mem_status >> 8) & 1,
               (mem_status >> 9) & 1,
               (mem_service_status >> 3) & 1);
        printf("LPDDR arena:  base=0x%016" PRIX64 " size=0x%08X (%u bytes)\n",
               arena_base_now, arena_size_now, arena_size_now);
        printf("  lowmem:     off=0x%08X size=0x%08X abs=0x%016" PRIX64 "\n",
               lowmem_off, lowmem_size_now, lowmem_abs);
        printf("  himem:      off=0x%08X size=0x%08X abs=0x%016" PRIX64 "\n",
               himem_off, himem_size_now, himem_abs);
        printf("  bios:       off=0x%08X size=0x%08X abs=0x%016" PRIX64 "\n",
               bios_off, bios_size_now, bios_abs);
        printf("  vgabios:    off=0x%08X size=0x%08X abs=0x%016" PRIX64 "\n",
               vgabios_off, vgabios_size_now, vgabios_abs);
        printf("  bootblob:   off=0x%08X size=0x%08X abs=0x%016" PRIX64 "\n",
               bootblob_off, bootblob_size_now, bootblob_abs);
    }

    if (want_watch_ud) {
        // Clear all capture registers
        *(volatile uint32_t *)(base + UD_DECODER_OFF) = 0x1;
        *(volatile uint32_t *)(base + EXC_LAST_OFF) = 0x1;
        *(volatile uint32_t *)(base + BRANCH_04F0_OFF) = 0x1;
        usleep(1000);
        printf("All debug registers cleared. Watching...\n");
        printf("Launch the program now. Press Ctrl+C to stop.\n");
        printf("Monitoring: UD_DECODER(0x378) EXC_LAST(0x37C) BRANCH_04F0(0x380) LAST_BRANCH(0x384)\n\n");
        fflush(stdout);
        int ud_count = 0;
        uint32_t prev_b04f0 = 0;
        while (1) {
            uint32_t ud = *(volatile uint32_t *)(base + UD_DECODER_OFF);
            uint32_t b04f0 = *(volatile uint32_t *)(base + BRANCH_04F0_OFF);
            uint32_t last_br = *(volatile uint32_t *)(base + LAST_BRANCH_OFF);

            if (ud != 0) {
                ud_count++;
                printf("[UD %d] bytes=%02X %02X %02X %02X\n",
                       ud_count,
                       ud & 0xFF, (ud >> 8) & 0xFF,
                       (ud >> 16) & 0xFF, (ud >> 24) & 0xFF);
                fflush(stdout);
                *(volatile uint32_t *)(base + UD_DECODER_OFF) = 0x1;
            }

            if (b04f0 != 0 && b04f0 != prev_b04f0) {
                uint16_t src_eip = (b04f0 >> 16) & 0xFFFF;
                uint16_t tgt_eip = b04f0 & 0xFFFF;
                printf("*** BRANCH_TO_04F0: src_eip=0x%04X -> tgt_eip=0x%04X ***\n",
                       src_eip, tgt_eip);
                fflush(stdout);
                prev_b04f0 = b04f0;
            }

            // Periodically show last_branch (every 2 seconds) for liveness
            {
                static int tick = 0;
                if (++tick >= 4000) {  // ~2s at 500us interval
                    uint16_t src = (last_br >> 16) & 0xFFFF;
                    uint16_t tgt = last_br & 0xFFFF;
                    printf("  [heartbeat] last_branch: 0x%04X -> 0x%04X\n", src, tgt);
                    fflush(stdout);
                    tick = 0;
                }
            }

            usleep(500);
        }
    }

    munmap((void *)base, BRIDGE_SPAN);
    close(fd);
    return 0;
}
