//! Camera-related messages (APP ↔ PI).
//!
//! The camera starts in standard mode (1024x768). It accepts a Fusion
//! configuration ([`CamConfig::fusion_preset`],
//! [`CamConfig::raw_fusion_preset`]) only after it has run in standard mode
//! for about [`WARMUP`]: the Fusion frame buffer cannot be allocated before
//! then. A session therefore sends [`CamConfig::warmup_preset`] (or
//! [`CamConfig::standard_preset`]) first, and a Fusion configuration once
//! [`WARMUP`] has passed.

use std::time::Duration;

use crate::codec;
use crate::error::{Result, WireError};

/// How long the camera has to run in standard mode before it accepts a
/// Fusion configuration (it needs about 14 s).
pub const WARMUP: Duration = Duration::from_secs(15);

/// Camera start/stop (2 bytes). Type 0x81.
///
/// APP→PI: 0x00=stop, 0x01=start, 0x03=start+streaming.
/// PI→APP: 0x00=off, 0x01=on.
#[derive(Debug, Clone)]
pub struct CamState {
    pub state: u8,
}

impl CamState {
    pub fn decode(payload: &[u8]) -> Result<Self> {
        if payload.len() < 2 {
            return Err(WireError::payload_too_short("CamState", 2, payload.len()));
        }
        Ok(Self { state: payload[1] })
    }

    pub fn encode(&self) -> Vec<u8> {
        vec![0x01, self.state]
    }
}

/// Camera configuration (52 bytes, S51 format). Type 0x82.
///
/// The raw-camera and buffer sub-sampling fields take `-1` for "not set".
/// A `0` in one of them reads as a real value to the camera and disturbs
/// its frame buffer allocation, which Fusion processing depends on; every
/// preset sets the fields it does not use to `-1`.
#[derive(Debug, Clone)]
pub struct CamConfig {
    pub dynamic_config: bool,
    /// Capture width (1024 standard, 1640 Fusion)
    pub resolution_width: i16,
    /// Capture height (768 standard, 1232 Fusion)
    pub resolution_height: i16,
    pub rotation: i16,
    pub ev: i16,
    /// JPEG quality (20 or 80)
    pub quality: u8,
    /// Camera framerate (10 or 20)
    pub framerate: u8,
    /// Streaming framerate (1 or 20)
    pub streaming_framerate: u8,
    /// Pre-trigger ring buffer time (ms)
    pub ringbuffer_pretime_ms: i16,
    /// Post-trigger ring buffer time (ms)
    pub ringbuffer_posttime_ms: i16,
    pub raw_camera_mode: u8,
    pub fusion_camera_mode: bool,
    /// Max raw shutter speed (FLOAT40)
    pub raw_shutter_speed_max: f64,
    pub raw_ev_roi_x: i16,
    pub raw_ev_roi_y: i16,
    pub raw_ev_roi_width: i16,
    pub raw_ev_roi_height: i16,
    pub raw_x_offset: i16,
    pub raw_bin44: bool,
    pub raw_live_preview_write_interval_ms: i16,
    pub raw_y_offset: i16,
    pub buffer_sub_sampling_pre_trigger_div: i16,
    pub buffer_sub_sampling_post_trigger_div: i16,
    /// Sub-sampling switch time offset (FLOAT40)
    pub buffer_sub_sampling_switch_time_offset: f64,
    pub buffer_sub_sampling_total_buffer_size: i16,
    pub buffer_sub_sampling_pre_trigger_buffer_size: i16,
}

impl CamConfig {
    /// Standard mode preset (1024x768), JPEG quality 20, streaming at 20
    /// fps, 2000 ms / 1500 ms ring buffer.
    ///
    /// A standard-mode configuration for the warmup before a Fusion
    /// configuration (see the [module docs](self)).
    #[must_use]
    pub fn standard_preset() -> Self {
        Self {
            dynamic_config: true,
            resolution_width: 1024,
            resolution_height: 768,
            rotation: 0,
            ev: 0,
            quality: 20,
            framerate: 20,
            streaming_framerate: 20,
            ringbuffer_pretime_ms: 2000,
            ringbuffer_posttime_ms: 1500,
            raw_camera_mode: 0,
            fusion_camera_mode: false,
            // Unused raw-camera fields: -1 = not set (see `CamConfig`).
            raw_shutter_speed_max: 0.0,
            raw_ev_roi_x: -1,
            raw_ev_roi_y: -1,
            raw_ev_roi_width: -1,
            raw_ev_roi_height: -1,
            raw_x_offset: -1,
            raw_bin44: false,
            raw_live_preview_write_interval_ms: -1,
            raw_y_offset: -1,
            buffer_sub_sampling_pre_trigger_div: -1,
            buffer_sub_sampling_post_trigger_div: -1,
            buffer_sub_sampling_switch_time_offset: -1.0,
            buffer_sub_sampling_total_buffer_size: -1,
            buffer_sub_sampling_pre_trigger_buffer_size: -1,
        }
    }

    /// Standard resolution (1024x768) at 20 fps, with the Fusion preset's
    /// JPEG quality (80), streaming rate (1 fps) and ring buffer (1000 ms /
    /// 4000 ms), and every unused raw-camera field `-1`.
    ///
    /// The configuration to send when a session starts, while the camera
    /// warms up in standard mode (see the [module docs](self)). It is also a
    /// complete configuration for a session that stays in standard mode.
    #[must_use]
    pub fn warmup_preset() -> Self {
        Self {
            dynamic_config: true,
            resolution_width: 1024,
            resolution_height: 768,
            rotation: 0,
            ev: 0,
            quality: 80,
            framerate: 20,
            streaming_framerate: 1,
            ringbuffer_pretime_ms: 1000,
            ringbuffer_posttime_ms: 4000,
            raw_camera_mode: 0,
            fusion_camera_mode: false,
            raw_shutter_speed_max: 0.0,
            raw_ev_roi_x: -1,
            raw_ev_roi_y: -1,
            raw_ev_roi_width: -1,
            raw_ev_roi_height: -1,
            raw_x_offset: -1,
            raw_bin44: false,
            raw_live_preview_write_interval_ms: -1,
            raw_y_offset: -1,
            buffer_sub_sampling_pre_trigger_div: -1,
            buffer_sub_sampling_post_trigger_div: -1,
            buffer_sub_sampling_switch_time_offset: -1.0,
            buffer_sub_sampling_total_buffer_size: -1,
            buffer_sub_sampling_pre_trigger_buffer_size: -1,
        }
    }

    /// [`warmup_preset`](Self::warmup_preset) streaming at 20 fps: the
    /// standard-mode configuration for aiming the device by its live video
    /// (the MJPEG stream on port 8080).
    ///
    /// The other presets stream at 1 fps or not at all. Send this one while
    /// the device is disarmed for alignment, and the configuration the
    /// session's camera mode calls for once alignment is over.
    #[must_use]
    pub fn alignment_preset() -> Self {
        Self {
            streaming_framerate: 20,
            ..Self::warmup_preset()
        }
    }

    /// Fusion mode preset (1640x1232), for older firmware.
    ///
    /// High-resolution JPEG Fusion mode where the APP controls the capture
    /// resolution.
    #[must_use]
    pub fn fusion_preset() -> Self {
        Self {
            dynamic_config: true,
            resolution_width: 1640,
            resolution_height: 1232,
            rotation: 0,
            ev: 0,
            quality: 80,
            framerate: 10,
            streaming_framerate: 1,
            ringbuffer_pretime_ms: 1000,
            ringbuffer_posttime_ms: 4000,
            raw_camera_mode: 0,
            fusion_camera_mode: false,
            raw_shutter_speed_max: 0.0,
            raw_ev_roi_x: -1,
            raw_ev_roi_y: -1,
            raw_ev_roi_width: -1,
            raw_ev_roi_height: -1,
            raw_x_offset: -1,
            raw_bin44: false,
            raw_live_preview_write_interval_ms: -1,
            raw_y_offset: -1,
            buffer_sub_sampling_pre_trigger_div: -1,
            buffer_sub_sampling_post_trigger_div: -1,
            buffer_sub_sampling_switch_time_offset: -1.0,
            buffer_sub_sampling_total_buffer_size: -1,
            buffer_sub_sampling_pre_trigger_buffer_size: -1,
        }
    }

    /// Raw Fusion mode preset (640x480, 180fps), for firmware BM17.04 and
    /// newer.
    ///
    /// High-speed raw capture mode where the Pi handles Fusion processing
    /// internally via `raw_camera_mode=7`. Apply it after the standard
    /// warmup.
    #[must_use]
    pub fn raw_fusion_preset() -> Self {
        Self {
            dynamic_config: true,
            resolution_width: 640,
            resolution_height: 480,
            rotation: 0,
            ev: -5,
            quality: 0,
            framerate: 180,
            streaming_framerate: 0,
            ringbuffer_pretime_ms: 100,
            ringbuffer_posttime_ms: 200,
            raw_camera_mode: 7,
            fusion_camera_mode: true,
            raw_shutter_speed_max: 1.0,
            raw_ev_roi_x: -1,
            raw_ev_roi_y: -1,
            raw_ev_roi_width: -1,
            raw_ev_roi_height: -1,
            raw_x_offset: 128,
            raw_bin44: false,
            raw_live_preview_write_interval_ms: 500,
            raw_y_offset: -1,
            buffer_sub_sampling_pre_trigger_div: -1,
            buffer_sub_sampling_post_trigger_div: -1,
            buffer_sub_sampling_switch_time_offset: -1.0,
            buffer_sub_sampling_total_buffer_size: -1,
            buffer_sub_sampling_pre_trigger_buffer_size: -1,
        }
    }

    /// Whether this config uses Fusion mode.
    ///
    /// Checks for either high-res Fusion (1640x1232, older firmware) or
    /// raw Fusion (raw_camera_mode=7, newer firmware BM17.04+).
    #[must_use]
    pub fn is_fusion(&self) -> bool {
        (self.resolution_width == 1640 && self.resolution_height == 1232)
            || self.raw_camera_mode == 7
    }

    pub fn decode(payload: &[u8]) -> Result<Self> {
        if payload.len() < 52 {
            return Err(WireError::payload_too_short("CamConfig", 52, payload.len()));
        }
        Ok(Self {
            dynamic_config: payload[1] != 0,
            resolution_width: codec::read_int16(payload, 2)?,
            resolution_height: codec::read_int16(payload, 4)?,
            rotation: codec::read_int16(payload, 6)?,
            ev: codec::read_int16(payload, 8)?,
            quality: payload[10],
            framerate: payload[11],
            streaming_framerate: payload[12],
            ringbuffer_pretime_ms: codec::read_int16(payload, 13)?,
            ringbuffer_posttime_ms: codec::read_int16(payload, 15)?,
            raw_camera_mode: payload[17],
            fusion_camera_mode: payload[18] != 0,
            raw_shutter_speed_max: codec::read_float40(payload, 19)?,
            raw_ev_roi_x: codec::read_int16(payload, 24)?,
            raw_ev_roi_y: codec::read_int16(payload, 26)?,
            raw_ev_roi_width: codec::read_int16(payload, 28)?,
            raw_ev_roi_height: codec::read_int16(payload, 30)?,
            raw_x_offset: codec::read_int16(payload, 32)?,
            raw_bin44: payload[34] != 0,
            raw_live_preview_write_interval_ms: codec::read_int16(payload, 35)?,
            raw_y_offset: codec::read_int16(payload, 37)?,
            buffer_sub_sampling_pre_trigger_div: codec::read_int16(payload, 39)?,
            buffer_sub_sampling_post_trigger_div: codec::read_int16(payload, 41)?,
            buffer_sub_sampling_switch_time_offset: codec::read_float40(payload, 43)?,
            buffer_sub_sampling_total_buffer_size: codec::read_int16(payload, 48)?,
            buffer_sub_sampling_pre_trigger_buffer_size: codec::read_int16(payload, 50)?,
        })
    }

    pub fn encode(&self) -> Vec<u8> {
        let mut buf = Vec::with_capacity(52);
        buf.push(0x33); // S51 size marker
        buf.push(self.dynamic_config as u8);
        codec::write_int16(&mut buf, self.resolution_width);
        codec::write_int16(&mut buf, self.resolution_height);
        codec::write_int16(&mut buf, self.rotation);
        codec::write_int16(&mut buf, self.ev);
        buf.push(self.quality);
        buf.push(self.framerate);
        buf.push(self.streaming_framerate);
        codec::write_int16(&mut buf, self.ringbuffer_pretime_ms);
        codec::write_int16(&mut buf, self.ringbuffer_posttime_ms);
        buf.push(self.raw_camera_mode);
        buf.push(self.fusion_camera_mode as u8);
        codec::write_float40(&mut buf, self.raw_shutter_speed_max);
        codec::write_int16(&mut buf, self.raw_ev_roi_x);
        codec::write_int16(&mut buf, self.raw_ev_roi_y);
        codec::write_int16(&mut buf, self.raw_ev_roi_width);
        codec::write_int16(&mut buf, self.raw_ev_roi_height);
        codec::write_int16(&mut buf, self.raw_x_offset);
        buf.push(self.raw_bin44 as u8);
        codec::write_int16(&mut buf, self.raw_live_preview_write_interval_ms);
        codec::write_int16(&mut buf, self.raw_y_offset);
        codec::write_int16(&mut buf, self.buffer_sub_sampling_pre_trigger_div);
        codec::write_int16(&mut buf, self.buffer_sub_sampling_post_trigger_div);
        codec::write_float40(&mut buf, self.buffer_sub_sampling_switch_time_offset);
        codec::write_int16(&mut buf, self.buffer_sub_sampling_total_buffer_size);
        codec::write_int16(&mut buf, self.buffer_sub_sampling_pre_trigger_buffer_size);
        buf
    }
}

/// Camera config request (3 bytes). Type 0x83.
///
/// Always `[02 01 05]`.
#[derive(Debug, Clone)]
pub struct CamConfigReq;

impl CamConfigReq {
    pub fn decode(_payload: &[u8]) -> Result<Self> {
        Ok(Self)
    }

    pub fn encode(&self) -> Vec<u8> {
        vec![0x02, 0x01, 0x05]
    }
}

/// Per-shot camera image notification (67B long, 2B short). Type 0x84.
#[derive(Debug, Clone)]
pub struct CamImageAvail {
    /// Streaming available (bit 0)
    pub streaming_available: bool,
    /// Fusion data available (bit 0 of fusion_flags)
    pub fusion_available: bool,
    /// Video available (bit 1 of fusion_flags)
    pub video_available: bool,
    /// ISO timestamp for streaming (null-padded, 32 bytes)
    pub streaming_timestamp: Option<String>,
    /// ISO timestamp for fusion (null-padded, 32 bytes)
    pub fusion_timestamp: Option<String>,
}

impl CamImageAvail {
    pub fn decode(payload: &[u8]) -> Result<Self> {
        if payload.is_empty() {
            return Err(WireError::payload_too_short("CamImageAvail", 1, 0));
        }

        if payload[0] == 0x42 {
            // Long form (67 bytes)
            if payload.len() < 67 {
                return Err(WireError::payload_too_short(
                    "CamImageAvail(long)",
                    67,
                    payload.len(),
                ));
            }
            let streaming_flags = payload[1];
            let fusion_flags = payload[2];

            let streaming_ts = parse_null_padded_string(&payload[3..35]);
            let fusion_ts = parse_null_padded_string(&payload[35..67]);

            Ok(Self {
                streaming_available: streaming_flags & 1 != 0,
                fusion_available: fusion_flags & 1 != 0,
                video_available: fusion_flags & 2 != 0,
                streaming_timestamp: streaming_ts,
                fusion_timestamp: fusion_ts,
            })
        } else {
            // Short form (2 bytes)
            let flags = if payload.len() > 1 { payload[1] } else { 0 };
            Ok(Self {
                streaming_available: flags & 1 != 0,
                fusion_available: false,
                video_available: false,
                streaming_timestamp: None,
                fusion_timestamp: None,
            })
        }
    }
}

/// Sensor activation data (APP→PI). Type 0x90.
///
/// Client-side licensing — device arms without it.
#[derive(Debug, Clone)]
pub struct SensorAct {
    pub payload: Vec<u8>,
}

impl SensorAct {
    pub fn decode(payload: &[u8]) -> Result<Self> {
        Ok(Self {
            payload: payload.to_vec(),
        })
    }

    pub fn encode(&self) -> Vec<u8> {
        self.payload.clone()
    }
}

/// Sensor activation response (PI→APP). Type 0x89.
///
/// Device certificate (842-char base64).
#[derive(Debug, Clone)]
pub struct SensorActResp {
    pub payload: Vec<u8>,
}

impl SensorActResp {
    pub fn decode(payload: &[u8]) -> Result<Self> {
        Ok(Self {
            payload: payload.to_vec(),
        })
    }
}

/// Parse a null-padded fixed-width string, returning None if empty.
fn parse_null_padded_string(data: &[u8]) -> Option<String> {
    let end = data.iter().position(|&b| b == 0).unwrap_or(data.len());
    if end == 0 {
        None
    } else {
        Some(String::from_utf8_lossy(&data[..end]).into_owned())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fusion_preset_values() {
        let preset = CamConfig::fusion_preset();
        assert!(preset.is_fusion());
        assert_eq!(preset.resolution_width, 1640);
        assert_eq!(preset.resolution_height, 1232);
        assert_eq!(preset.quality, 80);
        assert_eq!(preset.framerate, 10);
        assert_eq!(preset.streaming_framerate, 1);
        assert!(!preset.fusion_camera_mode);
    }

    #[test]
    fn fusion_preset_round_trip() {
        let preset = CamConfig::fusion_preset();
        let encoded = preset.encode();
        assert_eq!(encoded.len(), 52);
        let decoded = CamConfig::decode(&encoded).unwrap();
        assert!(decoded.is_fusion());
        assert_eq!(decoded.framerate, 10);
        assert!(!decoded.fusion_camera_mode);
        assert_eq!(decoded.encode(), encoded);
    }

    #[test]
    fn standard_preset_round_trip() {
        let preset = CamConfig::standard_preset();
        assert!(!preset.is_fusion());
        let encoded = preset.encode();
        let decoded = CamConfig::decode(&encoded).unwrap();
        assert!(!decoded.is_fusion());
        assert_eq!(decoded.encode(), encoded);
    }

    /// The warmup preset field by field, and its wire bytes.
    #[test]
    fn warmup_preset_values() {
        let expected = CamConfig {
            dynamic_config: true,
            resolution_width: 1024,
            resolution_height: 768,
            rotation: 0,
            ev: 0,
            quality: 80,
            framerate: 20,
            streaming_framerate: 1,
            ringbuffer_pretime_ms: 1000,
            ringbuffer_posttime_ms: 4000,
            raw_camera_mode: 0,
            fusion_camera_mode: false,
            raw_shutter_speed_max: 0.0,
            raw_ev_roi_x: -1,
            raw_ev_roi_y: -1,
            raw_ev_roi_width: -1,
            raw_ev_roi_height: -1,
            raw_x_offset: -1,
            raw_bin44: false,
            raw_live_preview_write_interval_ms: -1,
            raw_y_offset: -1,
            buffer_sub_sampling_pre_trigger_div: -1,
            buffer_sub_sampling_post_trigger_div: -1,
            buffer_sub_sampling_switch_time_offset: -1.0,
            buffer_sub_sampling_total_buffer_size: -1,
            buffer_sub_sampling_pre_trigger_buffer_size: -1,
        };
        let preset = CamConfig::warmup_preset();
        assert!(!preset.is_fusion());
        assert_eq!(preset.encode(), expected.encode());
        let hex: String = preset.encode().iter().map(|b| format!("{b:02x}")).collect();
        assert_eq!(
            hex,
            "3301040003000000000050140103e80fa000000000000000ffffffffffffffffffff00ffffffffffffffff0001c00000ffffffff"
        );
        assert_eq!(WARMUP, Duration::from_secs(15));
    }

    /// The alignment preset is the warmup preset streaming at 20 fps, and
    /// its wire bytes differ from the warmup's only in the streaming byte.
    #[test]
    fn alignment_preset_values() {
        let preset = CamConfig::alignment_preset();
        assert!(!preset.is_fusion());
        let mut expected = CamConfig::warmup_preset();
        expected.streaming_framerate = 20;
        assert_eq!(preset.encode(), expected.encode());
        let hex: String = preset.encode().iter().map(|b| format!("{b:02x}")).collect();
        assert_eq!(
            hex,
            "3301040003000000000050141403e80fa000000000000000ffffffffffffffffffff00ffffffffffffffff0001c00000ffffffff"
        );
        let decoded = CamConfig::decode(&preset.encode()).unwrap();
        assert_eq!(decoded.streaming_framerate, 20);
        assert_eq!(decoded.encode(), preset.encode());
    }

    #[test]
    fn decode_short_payload_fails() {
        assert!(CamConfig::decode(&[0u8; 51]).is_err());
    }
}
