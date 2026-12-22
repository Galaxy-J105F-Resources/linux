// SPDX-License-Identifier: GPL-2.0-only
/*
 * Playback half of the SC9830 audio codec: a digital part in the SoC and an
 * analog part in the SC2723 PMIC, reached over ADI. Drives the headphone jack
 * (class G amplifier) and the built-in speaker (class AB amplifier).
 *
 * Register values, order and delays come from Samsung's sprd-codec.c (v4), with
 * the amplifier settings of the SM-J105F's tiny_hw.xml.
 */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/sc2723-adi.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

/* Component registers: digital ones as they are, analog ones from ANA() on. */
#define ANA_BASE		0x1000
#define ANA(offset)		(ANA_BASE + (offset))
#define ANA_PHYS		0x40038600

#define AUD_TOP_CTL		0x00
#define  DAC_EN			(BIT(0) | BIT(2))
#define AUD_DAC_CTL		0x0c
#define  DAC_RATE		GENMASK(3, 0)
#define  DAC_RATE_44100		2
#define  DAC_RATE_48000		1
#define  DAC_MUTE_EN		BIT(15)
#define AUD_DAC_SDM_L		0x38
#define AUD_DAC_SDM_H		0x3c

#define ANA_PMU0		ANA(0x00)
#define  PA_SW_EN		BIT(15)
#define  PA_LDO_EN		BIT(14)
#define  PA_EN			BIT(13)
#define  OVP_LDO_EN		BIT(11)
#define  LDOCG_EN		BIT(10)
#define  VB_EN			BIT(9)
#define  VBO_EN			BIT(8)
#define  GND_PLGPD_EN		BIT(4)
#define ANA_PMU1		ANA(0x04)
#define  BG_EN			BIT(15)
#define  BG_IBIAS_EN		BIT(14)
#define  VCM_EN			BIT(13)
#define  VCM_BUF_EN		BIT(12)
#define  SEL_VCMI		BIT(11)
#define  VCMI_FAST_EN		BIT(10)
#define  LDOCG_FALL		GENMASK(3, 1)	/* EN_FAL_ILD, ISET_FAL, RAMP_EN */
#define  LDOVBO_FAST_EN		BIT(0)
#define ANA_PMU2		ANA(0x08)
#define  VCM_V			GENMASK(15, 13)
#define  VCM_V_3300		5
#define ANA_PMU3		ANA(0x0c)
#define  PA_AB_I		GENMASK(13, 11)
#define  PA_LDO_V		GENMASK(10, 8)
#define  PA_LDO_V_3600		7
#define ANA_PMU5		ANA(0x14)
#define  PA_OVP_V		GENMASK(15, 13)
#define  PA_OVP_4350		7
#define ANA_PMU6		ANA(0x18)
#define  PMU6_DEMI		0x0400		/* and over-current protection on */
#define ANA_CDC0		ANA(0x1c)
#define  DAC_CLK_EN		BIT(11)
#define  DRV_CLK_EN		BIT(8)
#define ANA_CDC2		ANA(0x24)
#define  DAC_ANA_EN		(BIT(15) | BIT(14))
#define  DACBUF_I_S		BIT(13)
#define  DACDC_RMV_EN		BIT(12)
#define  CLASS_D_SPD		GENMASK(11, 10)
#define  HP_EN			(BIT(8) | BIT(7))
#define  DIFF_EN		BIT(6)
#define  AOL_EN			BIT(4)
#define ANA_CDC3		ANA(0x28)
#define  CG_REF_EN		BIT(15)
#define  CG_CHP_EN		BIT(14)
#define  CG_HP_EN		(BIT(13) | BIT(12))
#define  CG_CHP_OSC		GENMASK(9, 7)
#define  CG_LPW			GENMASK(6, 5)
#define  CG_HP_MODE		BIT(3)
#define  CG_HPCAL_EN		BIT(2)
#define ANA_CDC4		ANA(0x2c)
#define  PA_D_EN		BIT(15)
#define  PA_DTRI_F		GENMASK(14, 13)
#define  PA_DEMI_EN		BIT(12)
#define ANA_CDC6		ANA(0x34)
#define  DAC_AOL		(BIT(13) | BIT(12))
#define ANA_CDC7		ANA(0x38)
#define  HP_CG			(BIT(11) | BIT(10))
#define  DAC_HP			(BIT(7) | BIT(2))	/* left to left, right to right */
#define ANA_CDC10		ANA(0x44)
#define  DACL_G			GENMASK(15, 13)
#define  DACR_G			GENMASK(12, 10)
#define ANA_CDC11		ANA(0x48)
#define  AOL_G			GENMASK(15, 12)
#define ANA_CDC12		ANA(0x4c)
#define  HPL_G			GENMASK(11, 8)
#define  HPR_G			GENMASK(7, 4)
#define ANA_CDC13		ANA(0x50)
#define ANA_CDC14		ANA(0x54)
#define  CG_G1			GENMASK(15, 10)
#define  CG_G2			GENMASK(9, 7)
#define ANA_CDC16		ANA(0x5c)
#define  CDC16_LOW_POWER	(GENMASK(15, 8) | GENMASK(2, 1))
#define  CDC16_LOW_POWER_VAL	((3 << 14) | (2 << 12) | (3 << 10) | (2 << 8) | GENMASK(2, 1))
#define ANA_HDT0		ANA(0x68)
#define  HEAD_INS_PD		BIT(10)
#define  HEAD_INS_VREF		GENMASK(9, 8)
#define  HEAD_INS_VREF_2100	3
#define  HEAD_DETECT_PD		BIT(7)
#define  HEAD_SDET		GENMASK(6, 5)
#define  HEAD_SDET_2500		1
#define ANA_HDT1		ANA(0x6c)
#define  HEAD_L_INT_PU_PD	BIT(14)
#define ANA_STS0		ANA(0x74)
#define  HEAD_INSERT_2		BIT(9)
#define  OVP_FLAG		BIT(6)
#define ANA_DANGL		ANA(0x80)
#define ANA_DANGR		ANA(0x84)
#define ANA_DIG_CFG0		ANA(0x8c)
#define  AUDIFA_DAC_EN		(BIT(9) | BIT(11))

/* PMIC, outside the audio block */
#define PMIC_MODULE_EN		0x40038800
#define  PMIC_HDT_EN		BIT(5)
#define  PMIC_AUD_EN		BIT(4)
#define PMIC_CLK_EN		0x40038804
#define  PMIC_CLK_HDT		(BIT(4) | BIT(3))
#define  PMIC_CLK_AUD		(BIT(1) | BIT(0))	/* 6.5 MHz, interface */
#define PMIC_RTC_EN		0x40038808
#define  PMIC_RTC_AUD		BIT(4)
#define PMIC_RST		0x4003880c
#define  PMIC_RST_AUD		GENMASK(11, 9)
#define PMIC_AUD_SLP		0x400388a4
#define PMIC_XTL_WAIT		0x400388e8
#define  PMIC_XTL_EN		BIT(8)
#define PMIC_AUDIO_CTRL0	0x400388fc
#define  PMIC_6P5M_TX_INV	BIT(1)
#define PMIC_ID_LOW		0x4003893c
#define  PMIC_VERSION		GENMASK(11, 0)

/* AON APB */
#define AON_EB0			0x0000
#define  AON_AUD_EB		(BIT(18) | BIT(17))	/* codec, interface */
#define AON_RST0		0x0008
#define  AON_AUD_RST		(BIT(19) | BIT(18))
#define AON_SINDRV_CTRL		0x0018
#define  AON_SINDRV_EN		BIT(0)
#define AON_VBC_CTRL		0x0020
#define  AON_AUDIF_AUTO		BIT(20)
#define  AON_AUD_OWNER		GENMASK(19, 18)

#define SPK_GAIN_MAX		10	/* what Samsung uses; the register goes to 15 */
#define HP_GAIN_MAX		8
#define JACK_POLL_MS		500

struct sc9830_codec {
	struct device *dev;
	struct snd_soc_component *component;
	void __iomem *base;
	struct regmap *aon;
	unsigned int rate;
	bool low_power;		/* PMIC revisions E, T and M */
	bool first_rev;
	struct snd_soc_jack jack;
	struct delayed_work jack_work;
	int jack_seen;
	struct delayed_work ovp_work;
	struct mutex pa_lock;	/* PA_EN: DAPM against the over-voltage check */
	bool pa_on;
};

static unsigned int codec_read(struct snd_soc_component *component, unsigned int reg)
{
	struct sc9830_codec *codec = snd_soc_component_get_drvdata(component);
	u16 val;

	if (reg < ANA_BASE)
		return readl(codec->base + reg);
	if (sc2723_adi_read(reg - ANA_BASE + ANA_PHYS, &val)) {
		dev_err_ratelimited(codec->dev, "cannot read %#x\n", reg);
		return 0;
	}
	return val;
}

static int codec_write(struct snd_soc_component *component, unsigned int reg,
		       unsigned int val)
{
	struct sc9830_codec *codec = snd_soc_component_get_drvdata(component);
	int ret;

	if (reg < ANA_BASE) {
		writel(val, codec->base + reg);
		return 0;
	}
	ret = sc2723_adi_update(reg - ANA_BASE + ANA_PHYS, 0xffff, val);
	if (ret)
		dev_err_ratelimited(codec->dev, "%#x did not take %#x\n", reg, val);
	return ret;
}

static void codec_update(struct sc9830_codec *codec, unsigned int reg,
			 unsigned int mask, unsigned int val)
{
	snd_soc_component_update_bits(codec->component, reg, mask, val);
}

static void codec_set_rate(struct sc9830_codec *codec)
{
	codec_update(codec, AUD_DAC_CTL, DAC_RATE,
		     codec->rate == 44100 ? DAC_RATE_44100 : DAC_RATE_48000);
}

static struct sc9830_codec *widget_codec(struct snd_soc_dapm_widget *w)
{
	return snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));
}

static int digital_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *k,
			 int event)
{
	struct sc9830_codec *codec = widget_codec(w);

	if (SND_SOC_DAPM_EVENT_OFF(event)) {
		regmap_clear_bits(codec->aon, AON_EB0, AON_AUD_EB);
		return 0;
	}
	regmap_set_bits(codec->aon, AON_EB0, AON_AUD_EB);
	regmap_clear_bits(codec->aon, AON_VBC_CTRL, AON_AUDIF_AUTO);
	regmap_set_bits(codec->aon, AON_SINDRV_CTRL, AON_SINDRV_EN);
	regmap_set_bits(codec->aon, AON_RST0, AON_AUD_RST);
	udelay(10);
	regmap_clear_bits(codec->aon, AON_RST0, AON_AUD_RST);

	codec_update(codec, AUD_DAC_CTL, DAC_MUTE_EN, 0);
	codec_set_rate(codec);
	codec_update(codec, AUD_DAC_SDM_L, 0xffff, 0x9999);
	codec_update(codec, AUD_DAC_SDM_H, 0xff, 0x1);
	return 0;
}

static int analog_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *k,
			int event)
{
	struct sc9830_codec *codec = widget_codec(w);

	if (SND_SOC_DAPM_EVENT_OFF(event)) {
		sc2723_adi_update(PMIC_CLK_EN, PMIC_CLK_AUD, 0);
		sc2723_adi_update(PMIC_RTC_EN, PMIC_RTC_AUD, 0);
		codec_update(codec, ANA_PMU1, VCM_BUF_EN | VCM_EN, 0);
		codec_update(codec, ANA_PMU1, BG_IBIAS_EN | BG_EN, 0);
		codec_update(codec, ANA_PMU0, VBO_EN, 0);
		msleep(20);
		codec_update(codec, ANA_PMU0, VB_EN, 0);
		return 0;
	}
	codec_update(codec, ANA_PMU0, VB_EN, VB_EN);
	codec_update(codec, ANA_PMU0, VBO_EN, VBO_EN);
	codec_update(codec, ANA_PMU1, BG_EN, BG_EN);
	codec_update(codec, ANA_PMU1, BG_IBIAS_EN, BG_IBIAS_EN);
	codec_update(codec, ANA_PMU1, VCM_EN, VCM_EN);
	codec_update(codec, ANA_PMU1, VCM_BUF_EN, VCM_BUF_EN);

	sc2723_adi_update(PMIC_CLK_EN, PMIC_CLK_AUD, PMIC_CLK_AUD);
	sc2723_adi_update(PMIC_AUDIO_CTRL0, PMIC_6P5M_TX_INV, PMIC_6P5M_TX_INV);
	sc2723_adi_update(PMIC_RTC_EN, PMIC_RTC_AUD, PMIC_RTC_AUD);
	sc2723_adi_update(PMIC_XTL_WAIT, PMIC_XTL_EN, PMIC_XTL_EN);
	sc2723_adi_update(PMIC_AUD_SLP, 0xffff, 0);

	codec_update(codec, ANA_PMU2, VCM_V, FIELD_PREP(VCM_V, VCM_V_3300));
	if (codec->low_power) {
		codec_update(codec, ANA_CDC16, CDC16_LOW_POWER, CDC16_LOW_POWER_VAL);
		codec_update(codec, ANA_CDC3, CG_HPCAL_EN, CG_HPCAL_EN);
	}
	codec_update(codec, ANA_PMU1, SEL_VCMI, SEL_VCMI);
	codec_update(codec, ANA_PMU1, VCMI_FAST_EN, VCMI_FAST_EN);
	codec_update(codec, ANA_CDC2, DACDC_RMV_EN, DACDC_RMV_EN);
	codec_update(codec, ANA_PMU1, LDOVBO_FAST_EN, LDOVBO_FAST_EN);
	codec_update(codec, ANA_PMU0, GND_PLGPD_EN, GND_PLGPD_EN);
	codec_update(codec, ANA_HDT1, HEAD_L_INT_PU_PD, HEAD_L_INT_PU_PD);

	codec_update(codec, ANA_CDC0, DAC_CLK_EN, DAC_CLK_EN);
	codec_update(codec, ANA_CDC0, DRV_CLK_EN, DRV_CLK_EN);
	return 0;
}

static int dac_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *k,
		     int event)
{
	struct sc9830_codec *codec = widget_codec(w);
	/* Samsung's 5 of 7; the newer PMICs count from another place */
	int gain = codec->low_power ? 1 : 5;

	if (SND_SOC_DAPM_EVENT_OFF(event)) {
		codec_update(codec, ANA_CDC2, DAC_ANA_EN, 0);
		codec_update(codec, ANA_CDC10, DACL_G | DACR_G, 0);
		codec_update(codec, ANA_DIG_CFG0, AUDIFA_DAC_EN, 0);
		codec_update(codec, AUD_TOP_CTL, DAC_EN, 0);
		return 0;
	}
	codec_update(codec, AUD_TOP_CTL, DAC_EN, DAC_EN);
	codec_update(codec, ANA_DIG_CFG0, AUDIFA_DAC_EN, AUDIFA_DAC_EN);
	codec_update(codec, ANA_CDC10, DACL_G | DACR_G,
		     FIELD_PREP(DACL_G, gain) | FIELD_PREP(DACR_G, gain));
	codec_update(codec, ANA_CDC2, DAC_ANA_EN, DAC_ANA_EN);
	return 0;
}

/* Above 4.35 V the amplifier must be off, whatever is playing. */
static void ovp_work(struct work_struct *work)
{
	struct sc9830_codec *codec = container_of(to_delayed_work(work),
						  struct sc9830_codec, ovp_work);

	mutex_lock(&codec->pa_lock);
	if (codec->pa_on) {
		bool over = codec_read(codec->component, ANA_STS0) & OVP_FLAG;

		if (over)
			dev_warn_ratelimited(codec->dev, "supply too high, speaker off\n");
		codec_update(codec, ANA_PMU0, PA_EN, over ? 0 : PA_EN);
		schedule_delayed_work(&codec->ovp_work, msecs_to_jiffies(500));
	}
	mutex_unlock(&codec->pa_lock);
}

static int speaker_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *k,
			 int event)
{
	struct sc9830_codec *codec = widget_codec(w);

	if (SND_SOC_DAPM_EVENT_OFF(event)) {
		mutex_lock(&codec->pa_lock);
		codec->pa_on = false;
		codec_update(codec, ANA_PMU0, PA_EN | PA_LDO_EN, 0);
		mutex_unlock(&codec->pa_lock);
		cancel_delayed_work_sync(&codec->ovp_work);
		msleep(2);
		codec_update(codec, ANA_PMU0, PA_SW_EN, 0);
		codec_update(codec, ANA_CDC6, DAC_AOL, 0);
		codec_update(codec, ANA_CDC2, AOL_EN, 0);
		codec_update(codec, ANA_PMU0, OVP_LDO_EN, 0);
		return 0;
	}
	codec_update(codec, ANA_CDC2, AOL_EN, AOL_EN);
	codec_update(codec, ANA_CDC6, DAC_AOL, DAC_AOL);

	/* class AB from the battery (tiny_hw.xml: "Inter PA Config" 304) */
	codec_update(codec, ANA_PMU3, PA_AB_I | PA_LDO_V,
		     FIELD_PREP(PA_LDO_V, PA_LDO_V_3600));
	codec_update(codec, ANA_PMU5, PA_OVP_V, FIELD_PREP(PA_OVP_V, PA_OVP_4350));
	codec_update(codec, ANA_PMU0, OVP_LDO_EN, OVP_LDO_EN);
	codec_update(codec, ANA_CDC4, PA_D_EN, 0);
	codec_update(codec, ANA_PMU6, 0xffff, PMU6_DEMI);
	codec_update(codec, ANA_CDC4, PA_DEMI_EN, PA_DEMI_EN);
	codec_update(codec, ANA_CDC2, DACBUF_I_S | CLASS_D_SPD, 0);
	codec_update(codec, ANA_PMU0, PA_LDO_EN, 0);
	codec_update(codec, ANA_PMU0, PA_SW_EN, PA_SW_EN);
	codec_update(codec, ANA_CDC4, PA_DTRI_F, FIELD_PREP(PA_DTRI_F, 3));
	msleep(20);		/* or it pops */

	mutex_lock(&codec->pa_lock);
	codec_update(codec, ANA_PMU0, PA_EN, PA_EN);
	codec->pa_on = true;
	mutex_unlock(&codec->pa_lock);
	schedule_delayed_work(&codec->ovp_work, msecs_to_jiffies(10));
	return 0;
}

static int headphone_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *k,
			   int event)
{
	struct sc9830_codec *codec = widget_codec(w);
	unsigned int cg = FIELD_PREP(CG_G1, 0x10) | FIELD_PREP(CG_G2, 7);

	if (SND_SOC_DAPM_EVENT_OFF(event)) {
		codec_update(codec, ANA_CDC3, CG_HP_EN, 0);
		msleep(10);
		if (!codec->low_power)
			codec_update(codec, ANA_CDC3, CG_HPCAL_EN, 0);
		codec_update(codec, ANA_CDC7, HP_CG, 0);
		codec_update(codec, ANA_CDC2, DIFF_EN, 0);
		codec_update(codec, ANA_CDC2, HP_EN, 0);
		codec_update(codec, ANA_CDC7, DAC_HP, 0);
		codec_update(codec, ANA_CDC3, CG_REF_EN, 0);
		codec_update(codec, ANA_PMU0, LDOCG_EN, 0);
		codec_update(codec, ANA_CDC3, CG_CHP_EN, 0);
		codec_update(codec, ANA_PMU1, LDOCG_FALL, 0);
		if (codec->first_rev) {
			codec_update(codec, ANA_DANGL, 0xffff, 0);
			codec_update(codec, ANA_DANGR, 0xffff, 0);
		}
		return 0;
	}
	/* class G supply (tiny_hw.xml: "Inter HP PA Config" 7489) */
	codec_update(codec, ANA_CDC3, CG_LPW,
		     FIELD_PREP(CG_LPW, codec->low_power ? 2 : 0));
	codec_update(codec, ANA_CDC3, CG_CHP_OSC, FIELD_PREP(CG_CHP_OSC, 1));
	codec_update(codec, ANA_CDC3, CG_REF_EN, CG_REF_EN);
	codec_update(codec, ANA_PMU0, LDOCG_EN, LDOCG_EN);
	codec_update(codec, ANA_CDC3, CG_CHP_EN, CG_CHP_EN);
	codec_update(codec, ANA_PMU1, LDOCG_FALL, LDOCG_FALL);
	codec_update(codec, ANA_HDT1, HEAD_L_INT_PU_PD, HEAD_L_INT_PU_PD);
	if (codec->first_rev) {
		codec_update(codec, ANA_DANGL, 0xffff, 0xffff);
		codec_update(codec, ANA_DANGR, 0xffff, 0xffff);
	}
	codec_update(codec, ANA_CDC13, CG_G1 | CG_G2, cg);
	codec_update(codec, ANA_CDC14, CG_G1 | CG_G2, cg);
	msleep(10);

	/* driver, mixer, then the class G output stage */
	codec_update(codec, ANA_CDC2, HP_EN, HP_EN);
	codec_update(codec, ANA_CDC2, DIFF_EN, DIFF_EN);
	codec_update(codec, ANA_CDC7, DAC_HP, DAC_HP);
	codec_update(codec, ANA_CDC7, HP_CG, HP_CG);
	codec_update(codec, ANA_CDC3, CG_HP_MODE, 0);
	codec_update(codec, ANA_CDC3, CG_HPCAL_EN, CG_HPCAL_EN);
	msleep(130);
	codec_update(codec, ANA_CDC3, CG_HP_EN, CG_HP_EN);
	return 0;
}

#define EVENT_ON_OFF	(SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD)
#define EVENT_AMP	(SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD)

/* Both off until switched on; named "Speaker Playback Switch" and so on. */
static const struct snd_kcontrol_new speaker_switch = SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new headphone_switch = SOC_DAPM_SINGLE_VIRT("Switch", 1);

static const struct snd_soc_dapm_widget codec_widgets[] = {
	SND_SOC_DAPM_SUPPLY_S("Digital Power", 1, SND_SOC_NOPM, 0, 0,
			      digital_event, EVENT_ON_OFF),
	SND_SOC_DAPM_SUPPLY_S("Analog Power", 2, SND_SOC_NOPM, 0, 0,
			      analog_event, EVENT_ON_OFF),
	SND_SOC_DAPM_DAC_E("DAC", "Codec Playback", SND_SOC_NOPM, 0, 0,
			   dac_event, EVENT_ON_OFF),
	SND_SOC_DAPM_SWITCH("Speaker Playback", SND_SOC_NOPM, 0, 0, &speaker_switch),
	SND_SOC_DAPM_SWITCH("Headphone Playback", SND_SOC_NOPM, 0, 0, &headphone_switch),
	SND_SOC_DAPM_OUT_DRV_E("Speaker Amp", SND_SOC_NOPM, 0, 0, NULL, 0,
			       speaker_event, EVENT_AMP),
	SND_SOC_DAPM_OUT_DRV_E("Headphone Amp", SND_SOC_NOPM, 0, 0, NULL, 0,
			       headphone_event, EVENT_AMP),
	SND_SOC_DAPM_OUTPUT("SPK"),
	SND_SOC_DAPM_OUTPUT("HP"),
	SND_SOC_DAPM_OUTPUT("Pace"),
};

static const struct snd_soc_dapm_route codec_routes[] = {
	{ "DAC", NULL, "Digital Power" },
	{ "DAC", NULL, "Analog Power" },
	{ "Speaker Playback", "Switch", "DAC" },
	{ "Headphone Playback", "Switch", "DAC" },
	{ "Speaker Amp", NULL, "Speaker Playback" },
	{ "Headphone Amp", NULL, "Headphone Playback" },
	{ "SPK", NULL, "Speaker Amp" },
	{ "HP", NULL, "Headphone Amp" },
	/* The DAC paces the VBC: without it a muted stream would never move on. */
	{ "Pace", NULL, "DAC" },
};

static const DECLARE_TLV_DB_SCALE(speaker_tlv, -2400, 300, 1);
/*
 * Relative to Samsung's setting, the highest step here: PulseAudio ignores a
 * scale that ends below 0 dB. The lowest step is still faintly audible.
 */
static const DECLARE_TLV_DB_SCALE(headphone_tlv, -2400, 300, 0);

/* The PMIC keeps both while the amplifiers are off. */
static const struct snd_kcontrol_new codec_controls[] = {
	SOC_SINGLE_RANGE_TLV("Speaker Playback Volume", ANA_CDC11, 12, 0, SPK_GAIN_MAX, 0,
			     speaker_tlv),
	SOC_DOUBLE_TLV("Headphone Playback Volume", ANA_CDC12, 8, 4, HP_GAIN_MAX, 0,
		       headphone_tlv),
};

static int codec_hw_params(struct snd_pcm_substream *substream,
			   struct snd_pcm_hw_params *params,
			   struct snd_soc_dai *dai)
{
	struct sc9830_codec *codec = snd_soc_dai_get_drvdata(dai);

	codec->rate = params_rate(params);
	/* powered down: digital_event() will set it */
	if (regmap_test_bits(codec->aon, AON_EB0, AON_AUD_EB) > 0)
		codec_set_rate(codec);
	return 0;
}

static const struct snd_soc_dai_ops codec_dai_ops = {
	.hw_params = codec_hw_params,
};

static struct snd_soc_dai_driver codec_dai = {
	.name = "sc9830-codec",
	.playback = {
		.stream_name = "Codec Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &codec_dai_ops,
};

static void jack_work(struct work_struct *work)
{
	struct sc9830_codec *codec = container_of(to_delayed_work(work),
						  struct sc9830_codec, jack_work);
	int in = !!(codec_read(codec->component, ANA_STS0) & HEAD_INSERT_2);

	/* two polls in a row, as a plug bounces on its way in */
	if (in == codec->jack_seen)
		snd_soc_jack_report(&codec->jack, in ? SND_JACK_HEADPHONE : 0,
				    SND_JACK_HEADPHONE);
	codec->jack_seen = in;
	schedule_delayed_work(&codec->jack_work, msecs_to_jiffies(JACK_POLL_MS));
}

static int codec_component_probe(struct snd_soc_component *component)
{
	struct sc9830_codec *codec = snd_soc_component_get_drvdata(component);
	int ret;

	codec->component = component;
	/* lowest step until somebody asks for sound */
	codec_update(codec, ANA_CDC11, AOL_G, 0);
	codec_update(codec, ANA_CDC12, HPL_G | HPR_G, 0);

	codec_update(codec, ANA_PMU1, LDOVBO_FAST_EN, LDOVBO_FAST_EN);
	codec_update(codec, ANA_HDT0,
		     HEAD_INS_PD | HEAD_DETECT_PD | HEAD_INS_VREF | HEAD_SDET,
		     FIELD_PREP(HEAD_INS_VREF, HEAD_INS_VREF_2100) |
		     FIELD_PREP(HEAD_SDET, HEAD_SDET_2500));

	ret = snd_soc_card_jack_new(component->card, "Headphone Jack",
				    SND_JACK_HEADPHONE, &codec->jack);
	if (ret)
		return ret;
	codec->jack_seen = -1;
	schedule_delayed_work(&codec->jack_work, 0);
	return 0;
}

static void codec_component_remove(struct snd_soc_component *component)
{
	struct sc9830_codec *codec = snd_soc_component_get_drvdata(component);

	cancel_delayed_work_sync(&codec->jack_work);
	codec_update(codec, ANA_CDC11, AOL_G, 0);
	codec_update(codec, ANA_CDC12, HPL_G | HPR_G, 0);
}

static const struct snd_soc_component_driver codec_component = {
	.name = "sc9830-codec",
	.probe = codec_component_probe,
	.remove = codec_component_remove,
	.read = codec_read,
	.write = codec_write,
	.controls = codec_controls,
	.num_controls = ARRAY_SIZE(codec_controls),
	.dapm_widgets = codec_widgets,
	.num_dapm_widgets = ARRAY_SIZE(codec_widgets),
	.dapm_routes = codec_routes,
	.num_dapm_routes = ARRAY_SIZE(codec_routes),
};

static void pmic_audio_off(void *unused)
{
	sc2723_adi_update(PMIC_CLK_EN, PMIC_CLK_HDT, 0);
	sc2723_adi_update(PMIC_MODULE_EN, PMIC_HDT_EN | PMIC_AUD_EN, 0);
}

static int sc9830_codec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sc9830_codec *codec;
	u16 version;
	int ret;

	codec = devm_kzalloc(dev, sizeof(*codec), GFP_KERNEL);
	if (!codec)
		return -ENOMEM;
	codec->dev = dev;
	codec->rate = 48000;
	mutex_init(&codec->pa_lock);
	INIT_DELAYED_WORK(&codec->jack_work, jack_work);
	INIT_DELAYED_WORK(&codec->ovp_work, ovp_work);

	codec->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(codec->base))
		return PTR_ERR(codec->base);
	codec->aon = syscon_regmap_lookup_by_phandle(dev->of_node, "sprd,aon-apb");
	if (IS_ERR(codec->aon))
		return dev_err_probe(dev, PTR_ERR(codec->aon), "no AON APB\n");

	ret = sc2723_adi_read(PMIC_ID_LOW, &version);
	if (ret)
		return dev_err_probe(dev, ret, "the PMIC does not answer\n");
	version &= PMIC_VERSION;
	codec->low_power = version == 0x090 || version == 0x0c0 || version == 0x0c1;
	codec->first_rev = version == 0;
	dev_info(dev, "SC2723 revision %#05x\n", version);

	/* The register block and jack detection stay on, the rest follows DAPM. */
	regmap_clear_bits(codec->aon, AON_VBC_CTRL, AON_AUD_OWNER);
	ret = sc2723_adi_update(PMIC_MODULE_EN, PMIC_HDT_EN | PMIC_AUD_EN,
				PMIC_HDT_EN | PMIC_AUD_EN);
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable the analog part\n");
	ret = devm_add_action_or_reset(dev, pmic_audio_off, NULL);
	if (ret)
		return ret;
	sc2723_adi_update(PMIC_RST, PMIC_RST_AUD, PMIC_RST_AUD);
	udelay(10);
	sc2723_adi_update(PMIC_RST, PMIC_RST_AUD, 0);
	sc2723_adi_update(PMIC_CLK_EN, PMIC_CLK_HDT, PMIC_CLK_HDT);

	platform_set_drvdata(pdev, codec);
	return devm_snd_soc_register_component(dev, &codec_component, &codec_dai, 1);
}

static const struct of_device_id sc9830_codec_of_match[] = {
	{ .compatible = "sprd,sc9830-codec" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc9830_codec_of_match);

static struct platform_driver sc9830_codec_driver = {
	.driver = {
		.name = "sc9830-codec",
		.of_match_table = sc9830_codec_of_match,
	},
	.probe = sc9830_codec_probe,
};
module_platform_driver(sc9830_codec_driver);

MODULE_DESCRIPTION("SC9830/SC2723 audio codec, playback");
MODULE_LICENSE("GPL");
