/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* PMK8550 SPMI ADC5_GEN3 10-thermistor board reader for Xiaomi 13 (fuxi, SM8550).
 *
 * Exact thermistor channels from official Xiaomi 13 OS3.0.310.0 dtbo_003.dts (adc@9000):
 *   pmk8550_xo_therm      : SID 0, ch 0x44 (0x044) - XO crystal / mainboard reference (78/80 C limit)
 *   pm8550_msm_therm      : SID 1, ch 0x44 (0x144) - SoC / mainboard quiet skin thermistor
 *   pm8550_cam_flash_therm: SID 1, ch 0x45 (0x145) - rear camera / MVFLASH thermal zone
 *   pm8550_wlan_therm     : SID 1, ch 0x46 (0x146) - WCN7850 front-end thermal zone
 *   pm8550_pa_therm_1     : SID 1, ch 0x47 (0x147) - RF PA / cellular modem thermal zone
 *   pm8550_rear_tof_therm : SID 1, ch 0x48 (0x148) - rear ToF / camera island thermal zone
 *   pm8550_charger_therm0 : SID 1, ch 0x49 (0x149) - primary charger IC thermal zone
 *   pm8550b_usb_therm     : SID 7, ch 0x47 (0x747) - USB-C connector NTC safety sensor
 *   pm8550b_wls_therm     : SID 7, ch 0x49 (0x749) - 50W Qi wireless charging coil thermistor
 *   pm8550b_wifi_therm    : SID 7, ch 0x4d (0x74d) - Wi-Fi / upper-frame thermal zone
 *
 * Pure freestanding C11/C++17 header: integer-only arithmetic, zero heap allocations, fail-closed
 * on SPMI APID EE 0 ownership and SDAM PERPH_TYPE == 0x2e identity check. */
#ifndef FUXI_ADC5_THERM_H
#define FUXI_ADC5_THERM_H

#include <stdint.h>
#include "BootResetCore.h"

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__APPLE__) && defined(KERNEL)
#define SHENG_ADC5_RO_CONST __attribute__((section("__DATA_CONST,__const")))
#else
#define SHENG_ADC5_RO_CONST
#endif

enum {
    SHENG_ADC5_PPID                = 0x090u, /* PMK8550 SID 0, SDAM 0x9000 (adc@9000) */
    SHENG_ADC5_REG_PERPH_TYPE      = 0x04u,
    SHENG_ADC5_PERPH_TYPE_SDAM     = 0x2eu,

    SHENG_ADC5_REG_HS              = 0x45u,
    SHENG_ADC5_HS_BUSY             = 0x80u,
    SHENG_ADC5_HS_READY            = 0x01u,

    SHENG_ADC5_REG_STATUS1         = 0x46u,
    SHENG_ADC5_STATUS1_CONV_FAULT  = 0x80u,
    SHENG_ADC5_STATUS1_EOC         = 0x01u,

    SHENG_ADC5_REG_EOC_STS         = 0x4au,
    SHENG_ADC5_EOC_CHAN_0          = 0x01u,
    SHENG_ADC5_REG_EOC_CLR         = 0x4bu,

    SHENG_ADC5_REG_CONV_ERR_CLR    = 0x4eu,
    SHENG_ADC5_CONV_ERR_CLR_REQ    = 0x01u,

    SHENG_ADC5_REG_SID             = 0x4fu,
    SHENG_ADC5_SID_MASK            = 0x0fu,
    SHENG_ADC5_REG_PERPH_CH        = 0x50u,
    SHENG_ADC5_CHAN_CONV_REQ       = 0x80u,
    SHENG_ADC5_REG_TIMER_SEL       = 0x51u,
    SHENG_ADC5_TIME_IMMEDIATE      = 0x01u,
    SHENG_ADC5_REG_DIG_PARAM       = 0x52u,
    SHENG_ADC5_DIG_CAL_MASK        = 0x30u,
    SHENG_ADC5_DIG_CAL_RATIOMETRIC = 0x10u,
    SHENG_ADC5_DIG_DEC_MASK        = 0x0cu,
    SHENG_ADC5_DIG_DEC_85          = 0x00u,
    SHENG_ADC5_REG_FAST_AVG        = 0x53u,
    SHENG_ADC5_FAST_AVG_EN         = 0x80u,
    SHENG_ADC5_FAST_AVG_MASK       = 0x07u,
    SHENG_ADC5_REG_CH_SEL_CTL      = 0x54u,
    SHENG_ADC5_REG_DELAY_CTL       = 0x55u,
    SHENG_ADC5_DELAY_MASK          = 0x0fu,
    SHENG_ADC5_DELAY_200US         = 0x02u,

    SHENG_ADC5_REG_CH0_DATA0       = 0x5cu,
    SHENG_ADC5_REG_CH0_DATA1       = 0x5du,
    SHENG_ADC5_REG_CONV_REQ        = 0xe5u,
    SHENG_ADC5_CONV_REQ_REQ        = 0x01u,

    SHENG_ADC5_USR_DATA_CHECK      = 0x8000u,
    SHENG_ADC5_RATIO_MAX_ADC7      = 16384u,
    SHENG_ADC5_R_PU_100K           = 100000u,

    SHENG_ADC5_HS_RETRIES          = 150u,
    SHENG_ADC5_HS_DELAY_US         = 100u,
    SHENG_ADC5_EOC_RETRIES         = 60u,
    SHENG_ADC5_EOC_DELAY_US        = 200u,

    SHENG_ADC5_TEMP_MIN_MC         = -30000,
    SHENG_ADC5_TEMP_MAX_MC         = 110000,

    /* Exact Xiaomi 13 (fuxi) 10 board thermistors from OS3.0.310.0 dtbo_003.dts. */
    FUXI_ADC5_XO_SID               = 0u, FUXI_ADC5_XO_CH        = 0x44u,
    FUXI_ADC5_MSM_SID              = 1u, FUXI_ADC5_MSM_CH       = 0x44u,
    FUXI_ADC5_CAM_FLASH_SID        = 1u, FUXI_ADC5_CAM_FLASH_CH = 0x45u,
    FUXI_ADC5_WLAN_SID             = 1u, FUXI_ADC5_WLAN_CH      = 0x46u,
    FUXI_ADC5_PA1_SID              = 1u, FUXI_ADC5_PA1_CH       = 0x47u,
    FUXI_ADC5_REAR_TOF_SID         = 1u, FUXI_ADC5_REAR_TOF_CH  = 0x48u,
    FUXI_ADC5_CHG0_SID             = 1u, FUXI_ADC5_CHG0_CH      = 0x49u,
    FUXI_ADC5_USB_SID              = 7u, FUXI_ADC5_USB_CH       = 0x47u,
    FUXI_ADC5_WLS_SID              = 7u, FUXI_ADC5_WLS_CH       = 0x49u,
    FUXI_ADC5_WIFI_SID             = 7u, FUXI_ADC5_WIFI_CH      = 0x4du,
    FUXI_ADC5_SENSOR_COUNT         = 10u,

    /* Validity bitmask (lower 5 bits keep 1:1 ABI with ShengBattery telemetry).
     * Per official dts_fuxi-sm8550.dtsi: pm8550_wlan_therm (0x146) is cpu_therm;
     * pmk8550_xo_therm (0x044) is kept separate as FUXI_ADC5_BIT_XO / xo_mc for MiCode 78/80 C trips. */
    SHENG_ADC5_BIT_QUIET           = 1u << 0, /* pm8550_msm_therm (0x144) */
    SHENG_ADC5_BIT_CPU             = 1u << 1, /* pm8550_wlan_therm / cpu_therm (0x146) */
    SHENG_ADC5_BIT_WIFI            = 1u << 2, /* pm8550b_wifi_therm (0x74d) */
    SHENG_ADC5_BIT_CHG0            = 1u << 3, /* pm8550_charger_therm0 (0x149) */
    SHENG_ADC5_BIT_USB             = 1u << 4, /* pm8550b_usb_therm (0x747) */
    FUXI_ADC5_BIT_WLS              = 1u << 5, /* pm8550b_wls_therm (0x749) */
    FUXI_ADC5_BIT_CAM_FLASH        = 1u << 6, /* pm8550_cam_flash_therm (0x145) */
    FUXI_ADC5_BIT_XO               = 1u << 7, /* pmk8550_xo_therm (0x044) */
    FUXI_ADC5_BIT_PA1              = 1u << 8, /* pm8550_pa_therm_1 (0x147) */
    FUXI_ADC5_BIT_REAR_TOF         = 1u << 9, /* pm8550_rear_tof_therm (0x148) */
    SHENG_ADC5_MASK_VIRTUAL        = SHENG_ADC5_BIT_QUIET | SHENG_ADC5_BIT_CPU |
                                     SHENG_ADC5_BIT_WIFI | SHENG_ADC5_BIT_CHG0
};

typedef void (*sheng_adc5_delay_us_fn)(void *ctx, uint32_t us);

struct sheng_adc5_found {
    uint32_t version;
    uint32_t apids;
    int apid;
    int owner;
};

struct sheng_adc5_dev {
    volatile uint32_t *obs_ch;
    volatile uint32_t *wr_ch;
    int apid;
    int owner;
    uint8_t ready;
    uint8_t perph_type;
};

struct sheng_adc5_board_therms {
    int32_t quiet_mc;      /* pm8550_msm_therm (0x144) */
    int32_t cpu_mc;        /* pm8550_wlan_therm / cpu_therm (0x146) */
    int32_t wifi_mc;       /* pm8550b_wifi_therm (0x74d) */
    int32_t charger0_mc;   /* pm8550_charger_therm0 (0x149) */
    int32_t usb_mc;        /* pm8550b_usb_therm (0x747) */
    int32_t wls_mc;        /* pm8550b_wls_therm (0x749) */
    int32_t cam_flash_mc;  /* pm8550_cam_flash_therm (0x145) */
    int32_t xo_mc;         /* pmk8550_xo_therm (0x044) */
    int32_t pa1_mc;        /* pm8550_pa_therm_1 (0x147) */
    int32_t rear_tof_mc;   /* pm8550_rear_tof_therm (0x148) */
    uint32_t valid_mask;
    uint32_t faults;
};

struct sheng_adc5_map_pt {
    int32_t r_ohm;
    int32_t temp_mc;
};

/* Exact 100 kOhm NTC LUT in true millidegrees Celsius (degC * 1000, -40 C to +127 C).
 * Resistance values from QTI ADC5 Gen3 adcmap7_100k (R25 = 100000 Ohm -> 25000 mC);
 * temperatures converted from QTI Q10 (degC * 1024) to exact millidegrees Celsius (degC * 1000). */
static const struct sheng_adc5_map_pt kShengAdcmap7_100k[168] SHENG_ADC5_RO_CONST = {
    { 4250657, -40000 }, { 3962085, -39000 }, { 3694875, -38000 }, { 3447322, -37000 },
    { 3217867, -36000 }, { 3005082, -35000 }, { 2807660, -34000 }, { 2624405, -33000 },
    { 2454218, -32000 }, { 2296094, -31000 }, { 2149108, -30000 }, { 2012414, -29000 },
    { 1885232, -28000 }, { 1766846, -27000 }, { 1656598, -26000 }, { 1553884, -25000 },
    { 1458147, -24000 }, { 1368873, -23000 }, { 1285590, -22000 }, { 1207863, -21000 },
    { 1135290, -20000 }, { 1067501, -19000 }, { 1004155, -18000 }, {  944935, -17000 },
    {  889550, -16000 }, {  837731, -15000 }, {  789229, -14000 }, {  743813, -13000 },
    {  701271, -12000 }, {  661405, -11000 }, {  624032, -10000 }, {  588982,  -9000 },
    {  556100,  -8000 }, {  525239,  -7000 }, {  496264,  -6000 }, {  469050,  -5000 },
    {  443480,  -4000 }, {  419448,  -3000 }, {  396851,  -2000 }, {  375597,  -1000 },
    {  355598,      0 }, {  336775,   1000 }, {  319052,   2000 }, {  302359,   3000 },
    {  286630,   4000 }, {  271806,   5000 }, {  257829,   6000 }, {  244646,   7000 },
    {  232209,   8000 }, {  220471,   9000 }, {  209390,  10000 }, {  198926,  11000 },
    {  189040,  12000 }, {  179698,  13000 }, {  170868,  14000 }, {  162519,  15000 },
    {  154622,  16000 }, {  147150,  17000 }, {  140079,  18000 }, {  133385,  19000 },
    {  127046,  20000 }, {  121042,  21000 }, {  115352,  22000 }, {  109960,  23000 },
    {  104848,  24000 }, {  100000,  25000 }, {   95402,  26000 }, {   91038,  27000 },
    {   86897,  28000 }, {   82965,  29000 }, {   79232,  30000 }, {   75686,  31000 },
    {   72316,  32000 }, {   69114,  33000 }, {   66070,  34000 }, {   63176,  35000 },
    {   60423,  36000 }, {   57804,  37000 }, {   55312,  38000 }, {   52940,  39000 },
    {   50681,  40000 }, {   48531,  41000 }, {   46482,  42000 }, {   44530,  43000 },
    {   42670,  44000 }, {   40897,  45000 }, {   39207,  46000 }, {   37595,  47000 },
    {   36057,  48000 }, {   34590,  49000 }, {   33190,  50000 }, {   31853,  51000 },
    {   30577,  52000 }, {   29358,  53000 }, {   28194,  54000 }, {   27082,  55000 },
    {   26020,  56000 }, {   25004,  57000 }, {   24033,  58000 }, {   23104,  59000 },
    {   22216,  60000 }, {   21367,  61000 }, {   20554,  62000 }, {   19776,  63000 },
    {   19031,  64000 }, {   18318,  65000 }, {   17636,  66000 }, {   16982,  67000 },
    {   16355,  68000 }, {   15755,  69000 }, {   15180,  70000 }, {   14628,  71000 },
    {   14099,  72000 }, {   13592,  73000 }, {   13106,  74000 }, {   12640,  75000 },
    {   12192,  76000 }, {   11762,  77000 }, {   11350,  78000 }, {   10954,  79000 },
    {   10574,  80000 }, {   10209,  81000 }, {    9858,  82000 }, {    9521,  83000 },
    {    9197,  84000 }, {    8886,  85000 }, {    8587,  86000 }, {    8299,  87000 },
    {    8023,  88000 }, {    7757,  89000 }, {    7501,  90000 }, {    7254,  91000 },
    {    7017,  92000 }, {    6789,  93000 }, {    6570,  94000 }, {    6358,  95000 },
    {    6155,  96000 }, {    5959,  97000 }, {    5770,  98000 }, {    5588,  99000 },
    {    5412, 100000 }, {    5243, 101000 }, {    5080, 102000 }, {    4923, 103000 },
    {    4771, 104000 }, {    4625, 105000 }, {    4484, 106000 }, {    4348, 107000 },
    {    4217, 108000 }, {    4090, 109000 }, {    3968, 110000 }, {    3850, 111000 },
    {    3736, 112000 }, {    3626, 113000 }, {    3519, 114000 }, {    3417, 115000 },
    {    3317, 116000 }, {    3221, 117000 }, {    3129, 118000 }, {    3039, 119000 },
    {    2952, 120000 }, {    2868, 121000 }, {    2787, 122000 }, {    2709, 123000 },
    {    2633, 124000 }, {    2560, 125000 }, {    2489, 126000 }, {    2420, 127000 }
};

static inline int sheng_adc5_find(const struct br_arbiter *a, struct sheng_adc5_found *f)
{
    if (!a || !a->core || !a->cnfg || !f) return 1;
    f->version = a->core[0];
    f->apids = a->core[BR_FEATURES / 4] & BR_FEATURES_APIDS_MASK;
    f->apid = -1;
    f->owner = -1;
    if (f->version < BR_VERSION_V7_MIN || f->version >= BR_VERSION_V8_MIN) return 1;
    if (!f->apids || f->apids > 1024u) return 2;
    for (uint32_t i = 0; i < f->apids; ++i) {
        const uint32_t map = a->core[(BR_APID_MAP + 4u * i) / 4u];
        if (!map || ((map >> 8) & 0xfffu) != SHENG_ADC5_PPID) continue;
        const int owner = (int)(a->cnfg[(BR_CNFG_OWNER + 4u * i) / 4u] & 7u);
        if (f->apid < 0 || owner == (int)a->ee) {
            f->apid = (int)i;
            f->owner = owner;
        }
    }
    if (f->apid < 0) return 3;
    if (f->owner != (int)a->ee) return 4;
    return 0;
}

static inline int sheng_adc5_reg_read8(const struct sheng_adc5_dev *dev, uint8_t reg, uint8_t *val)
{
    if (!dev || !dev->obs_ch || !val) return -22;
    dev->obs_ch[BR_CMD / 4] = br_cmd(BR_OP_EXT_READL, reg, 0);
    const int rc = br_wait(dev->obs_ch);
    if (rc) return -rc;
    *val = (uint8_t)dev->obs_ch[BR_RDATA0 / 4];
    return 0;
}

static inline int sheng_adc5_reg_write8(const struct sheng_adc5_dev *dev, uint8_t reg, uint8_t val)
{
    if (!dev || !dev->wr_ch) return -22;
    dev->wr_ch[BR_WDATA0 / 4] = val;
    dev->wr_ch[BR_CMD / 4] = br_cmd(BR_OP_EXT_WRITEL, reg, 0);
    const int rc = br_wait(dev->wr_ch);
    return rc ? -rc : 0;
}

static inline int sheng_adc5_probe(struct sheng_adc5_dev *dev)
{
    if (!dev || !dev->obs_ch || !dev->wr_ch || dev->apid < 0) return -22;
    uint8_t ptype = 0, hs = 0;
    int rc = sheng_adc5_reg_read8(dev, SHENG_ADC5_REG_PERPH_TYPE, &ptype);
    if (rc) return rc;
    dev->perph_type = ptype;
    if (ptype != SHENG_ADC5_PERPH_TYPE_SDAM) return -19;
    rc = sheng_adc5_reg_read8(dev, SHENG_ADC5_REG_HS, &hs);
    if (rc) return rc;
    dev->ready = 1u;
    return 0;
}

static inline int32_t sheng_adc5_res_to_temp_mc(int64_t resistance)
{
    const unsigned count = (unsigned)(sizeof(kShengAdcmap7_100k) / sizeof(kShengAdcmap7_100k[0]));
    unsigned i = 0;
    while (i < count && (int64_t)kShengAdcmap7_100k[i].r_ohm > resistance) ++i;
    if (i == 0u) return kShengAdcmap7_100k[0].temp_mc;
    if (i >= count) return kShengAdcmap7_100k[count - 1u].temp_mc;
    const int64_t x0 = kShengAdcmap7_100k[i - 1u].r_ohm;
    const int64_t y0 = kShengAdcmap7_100k[i - 1u].temp_mc;
    const int64_t x1 = kShengAdcmap7_100k[i].r_ohm;
    const int64_t y1 = kShengAdcmap7_100k[i].temp_mc;
    if (x0 <= x1) return (int32_t)y0;
    /* x0 > resistance >= x1 and y1 > y0 (1000 mC/step), so numerator and denominator are strictly
     * non-negative across both negative and positive temperatures (exact monotonic nearest rounding). */
    const int64_t dx = x0 - x1;
    const int64_t num = (x0 - resistance) * (y1 - y0) + (dx / 2);
    return (int32_t)(y0 + (num / dx));
}

static inline int sheng_adc5_code_to_temp_mc(uint16_t adc_code, int32_t *temp_mc_out)
{
    if (!temp_mc_out) return -22;
    if (adc_code == SHENG_ADC5_USR_DATA_CHECK || adc_code >= SHENG_ADC5_RATIO_MAX_ADC7) return -22;
    const int64_t denom = (int64_t)SHENG_ADC5_RATIO_MAX_ADC7 - (int64_t)adc_code;
    const int64_t resistance = ((int64_t)adc_code * (int64_t)SHENG_ADC5_R_PU_100K) / denom;
    *temp_mc_out = sheng_adc5_res_to_temp_mc(resistance);
    return 0;
}

static inline int sheng_adc5_wait_hs(const struct sheng_adc5_dev *dev, sheng_adc5_delay_us_fn delay_us, void *delay_ctx)
{
    uint8_t hs = 0, req = 1u;
    for (unsigned n = 0; n < SHENG_ADC5_HS_RETRIES; ++n) {
        int rc = sheng_adc5_reg_read8(dev, SHENG_ADC5_REG_HS, &hs);
        if (rc) return rc;
        if (hs == SHENG_ADC5_HS_READY) {
            rc = sheng_adc5_reg_read8(dev, SHENG_ADC5_REG_CONV_REQ, &req);
            if (rc) return rc;
            if (req == 0u) return 0;
        }
        if (delay_us) delay_us(delay_ctx, SHENG_ADC5_HS_DELAY_US);
    }
    return -60;
}

static inline int sheng_adc5_clear_status(const struct sheng_adc5_dev *dev, uint8_t clr_reg, uint8_t clr_val)
{
    int rc = sheng_adc5_reg_write8(dev, clr_reg, clr_val);
    if (rc) return rc;
    rc = sheng_adc5_reg_write8(dev, SHENG_ADC5_REG_PERPH_CH, 0u);
    if (rc) return rc;
    return sheng_adc5_reg_write8(dev, SHENG_ADC5_REG_CONV_REQ, SHENG_ADC5_CONV_REQ_REQ);
}

static inline int sheng_adc5_convert_ratiometric_100k(
    const struct sheng_adc5_dev *dev,
    uint8_t sid,
    uint8_t chan,
    sheng_adc5_delay_us_fn delay_us,
    void *delay_ctx,
    uint16_t *code_out)
{
    if (!dev || !dev->ready || !code_out) return -22;
    int rc = sheng_adc5_wait_hs(dev, delay_us, delay_ctx);
    if (rc) return rc;

    uint8_t buf[7];
    for (uint8_t i = 0; i < 7u; ++i) {
        rc = sheng_adc5_reg_read8(dev, (uint8_t)(SHENG_ADC5_REG_SID + i), &buf[i]);
        if (rc) return rc;
    }

    buf[0] = (uint8_t)(sid & SHENG_ADC5_SID_MASK);
    buf[1] = (uint8_t)(SHENG_ADC5_CHAN_CONV_REQ | 0u);
    buf[2] = SHENG_ADC5_TIME_IMMEDIATE;
    buf[3] = (uint8_t)((buf[3] & (uint8_t)~(SHENG_ADC5_DIG_CAL_MASK | SHENG_ADC5_DIG_DEC_MASK)) |
                       SHENG_ADC5_DIG_CAL_RATIOMETRIC | SHENG_ADC5_DIG_DEC_85);
    buf[4] = (uint8_t)((buf[4] & (uint8_t)~SHENG_ADC5_FAST_AVG_MASK) | SHENG_ADC5_FAST_AVG_EN);
    buf[5] = chan;
    buf[6] = (uint8_t)((buf[6] & (uint8_t)~SHENG_ADC5_DELAY_MASK) | SHENG_ADC5_DELAY_200US);

    for (uint8_t i = 0; i < 7u; ++i) {
        rc = sheng_adc5_reg_write8(dev, (uint8_t)(SHENG_ADC5_REG_SID + i), buf[i]);
        if (rc) return rc;
    }
    rc = sheng_adc5_reg_write8(dev, SHENG_ADC5_REG_CONV_REQ, SHENG_ADC5_CONV_REQ_REQ);
    if (rc) return rc;

    uint8_t eoc = 0, st1 = 0;
    int done = 0;
    for (unsigned n = 0; n < SHENG_ADC5_EOC_RETRIES; ++n) {
        rc = sheng_adc5_reg_read8(dev, SHENG_ADC5_REG_EOC_STS, &eoc);
        if (rc) return rc;
        if (eoc & SHENG_ADC5_EOC_CHAN_0) {
            done = 1;
            break;
        }
        rc = sheng_adc5_reg_read8(dev, SHENG_ADC5_REG_STATUS1, &st1);
        if (rc) return rc;
        if (st1 & SHENG_ADC5_STATUS1_CONV_FAULT) {
            (void)sheng_adc5_clear_status(dev, SHENG_ADC5_REG_CONV_ERR_CLR, SHENG_ADC5_CONV_ERR_CLR_REQ);
            return -5;
        }
        if (delay_us) delay_us(delay_ctx, SHENG_ADC5_EOC_DELAY_US);
    }
    if (!done) return -60;

    uint8_t d0 = 0, d1 = 0;
    rc = sheng_adc5_reg_read8(dev, SHENG_ADC5_REG_CH0_DATA0, &d0);
    if (!rc) rc = sheng_adc5_reg_read8(dev, SHENG_ADC5_REG_CH0_DATA1, &d1);
    const int clr_rc = sheng_adc5_clear_status(dev, SHENG_ADC5_REG_EOC_CLR, SHENG_ADC5_EOC_CHAN_0);
    if (rc) return rc;
    if (clr_rc) return clr_rc;

    const uint16_t code = (uint16_t)(((uint16_t)d1 << 8) | d0);
    if (code == SHENG_ADC5_USR_DATA_CHECK || code >= SHENG_ADC5_RATIO_MAX_ADC7) return -22;
    *code_out = code;
    return 0;
}

static inline int sheng_adc5_read_therm_mc(
    const struct sheng_adc5_dev *dev,
    uint8_t sid,
    uint8_t chan,
    sheng_adc5_delay_us_fn delay_us,
    void *delay_ctx,
    int32_t *temp_mc_out)
{
    uint16_t code = 0;
    int rc = sheng_adc5_convert_ratiometric_100k(dev, sid, chan, delay_us, delay_ctx, &code);
    if (rc) return rc;
    int32_t mc = 0;
    rc = sheng_adc5_code_to_temp_mc(code, &mc);
    if (rc) return rc;
    if (mc < SHENG_ADC5_TEMP_MIN_MC || mc > SHENG_ADC5_TEMP_MAX_MC) return -34;
    *temp_mc_out = mc;
    return 0;
}

/* Lightweight single-channel read of pmk8550_xo_therm (SID 0, ch 0x44) for battery-mode thermal polling. */
static inline int fuxi_adc5_read_xo_mc(
    const struct sheng_adc5_dev *dev,
    sheng_adc5_delay_us_fn delay_us,
    void *delay_ctx,
    int32_t *xo_mc_out)
{
    return sheng_adc5_read_therm_mc(dev, FUXI_ADC5_XO_SID, FUXI_ADC5_XO_CH, delay_us, delay_ctx, xo_mc_out);
}

/* Sample all 10 Xiaomi 13 (fuxi) board thermistors in one pass. */
static inline void sheng_adc5_read_board_therms(
    const struct sheng_adc5_dev *dev,
    sheng_adc5_delay_us_fn delay_us,
    void *delay_ctx,
    struct sheng_adc5_board_therms *out)
{
    if (!out) return;
    out->quiet_mc = out->cpu_mc = out->wifi_mc = out->charger0_mc = out->usb_mc = 0;
    out->wls_mc = out->cam_flash_mc = out->xo_mc = out->pa1_mc = out->rear_tof_mc = 0;
    out->valid_mask = 0u;
    out->faults = 0u;
    if (!dev || !dev->ready) return;

    static const struct { uint8_t sid, ch; uint32_t bit; } kChans[FUXI_ADC5_SENSOR_COUNT] SHENG_ADC5_RO_CONST = {
        { FUXI_ADC5_MSM_SID,       FUXI_ADC5_MSM_CH,       SHENG_ADC5_BIT_QUIET    },
        { FUXI_ADC5_WLAN_SID,      FUXI_ADC5_WLAN_CH,      SHENG_ADC5_BIT_CPU      },
        { FUXI_ADC5_WIFI_SID,      FUXI_ADC5_WIFI_CH,      SHENG_ADC5_BIT_WIFI     },
        { FUXI_ADC5_CHG0_SID,      FUXI_ADC5_CHG0_CH,      SHENG_ADC5_BIT_CHG0     },
        { FUXI_ADC5_USB_SID,       FUXI_ADC5_USB_CH,       SHENG_ADC5_BIT_USB      },
        { FUXI_ADC5_WLS_SID,       FUXI_ADC5_WLS_CH,       FUXI_ADC5_BIT_WLS       },
        { FUXI_ADC5_CAM_FLASH_SID, FUXI_ADC5_CAM_FLASH_CH, FUXI_ADC5_BIT_CAM_FLASH },
        { FUXI_ADC5_XO_SID,        FUXI_ADC5_XO_CH,        FUXI_ADC5_BIT_XO        },
        { FUXI_ADC5_PA1_SID,       FUXI_ADC5_PA1_CH,       FUXI_ADC5_BIT_PA1       },
        { FUXI_ADC5_REAR_TOF_SID,  FUXI_ADC5_REAR_TOF_CH,  FUXI_ADC5_BIT_REAR_TOF  },
    };
    int32_t *dst[FUXI_ADC5_SENSOR_COUNT] = {
        &out->quiet_mc, &out->cpu_mc, &out->wifi_mc, &out->charger0_mc, &out->usb_mc,
        &out->wls_mc, &out->cam_flash_mc, &out->xo_mc, &out->pa1_mc, &out->rear_tof_mc,
    };
    for (unsigned i = 0; i < FUXI_ADC5_SENSOR_COUNT; ++i) {
        int32_t mc = 0;
        if (sheng_adc5_read_therm_mc(dev, kChans[i].sid, kChans[i].ch, delay_us, delay_ctx, &mc) == 0) {
            *dst[i] = mc;
            out->valid_mask |= kChans[i].bit;
        } else {
            out->faults++;
        }
    }
}

#ifdef __cplusplus
}
#endif
#endif
