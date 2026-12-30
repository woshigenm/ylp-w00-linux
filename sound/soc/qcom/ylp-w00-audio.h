/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __SOUND_SOC_QCOM_YLP_W00_AUDIO_H
#define __SOUND_SOC_QCOM_YLP_W00_AUDIO_H

#include <linux/device.h>
#include <linux/soc/qcom/ylp-w00-quirks.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/*
 * Board-layer audio policy for Honor YLP-W00.
 *
 * Keep board-specific speaker/TDM decisions here rather than spreading
 * them through the shared sc8280xp sound card driver.
 */

#define YLP_W00_TDM_SPEAKER_CHANNELS	8
#define YLP_W00_SPEAKER_VOLUME_CAP_Q13	8192
#define YLP_W00_SPEAKER_VOLUME_CAP_CTL \
	"stream2.vol_ctrl2 MultiMedia3 Playback Volu"

static inline bool ylp_w00_is_speaker_tdm_dai(unsigned int dai_id,
					      unsigned int aif_tdm_rx_0)
{
	return dai_id == aif_tdm_rx_0 && ylp_w00_machine();
}

static inline void
ylp_w00_tdm_speaker_hw_params(struct snd_pcm_hw_params *params, bool s32)
{
	struct snd_interval *channels = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	/* YLP-W00 speakers: 8-slot 24/32-bit TDM on VA QAIF IF0. */
	snd_mask_none(fmt);
	snd_mask_set_format(fmt, s32 ? SNDRV_PCM_FORMAT_S32_LE :
				     SNDRV_PCM_FORMAT_S24_LE);
	channels->min = YLP_W00_TDM_SPEAKER_CHANNELS;
	channels->max = YLP_W00_TDM_SPEAKER_CHANNELS;
}

static inline void ylp_w00_limit_speaker_volume(struct snd_soc_card *card)
{
	int ret;

	/*
	 * YLP-W00 speaker stream: cap MultiMedia3 playback volume at 0 dB
	 * (8192, Q13) as a static safety net until active ADSP smartpa
	 * protection is available. Called after DAPM/topology controls are
	 * created (card->fixup_controls hook); the ALSA kcontrol name is
	 * truncated to the 44-byte limit by topology.
	 */
	ret = snd_soc_limit_volume(card, YLP_W00_SPEAKER_VOLUME_CAP_CTL,
				   YLP_W00_SPEAKER_VOLUME_CAP_Q13);
	if (ret)
		dev_dbg(card->dev,
			"YLP-W00 speaker volume cap control not found: %d\n",
			ret);
}

#endif /* __SOUND_SOC_QCOM_YLP_W00_AUDIO_H */
