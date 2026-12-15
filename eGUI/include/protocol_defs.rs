#[derive(Debug, PartialEq, Clone, Copy)]
pub enum NatskaRxState {
    NatskaSof1,
    NatskaSof2,
    NatskaCmd,
    NatskaLength,
    NatskaPayload,
    NatskaCrcLo,
    NatskaCrcHi,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct TelemetryPoint {
    pub t_sec: f64,
    pub step_in: f64,
    pub pwm: f64,
    pub adc_stm32_pwm: f64,
    pub main_output: f64,
    pub lag_out: f64,
    pub lead_out: f64,
    pub int_out: f64,
    pub diff_out: f64,
    pub gate_mask_6ch: u8,
}

pub const CRC16_TABLE: [u16; 256] = [
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
    0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
    0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
    0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
    0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
    0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
    0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
    0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
    0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41,
    0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49,
    0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70,
    0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78,
    0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F,
    0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067,
    0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E,
    0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256,
    0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D,
    0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
    0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C,
    0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634,
    0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB,
    0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3,
    0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
    0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92,
    0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9,
    0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1,
    0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8,
    0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0,
];

pub fn crc16_lookup(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        let idx = ((crc >> 8) as u8) ^ b;
        crc = (crc << 8) ^ CRC16_TABLE[idx as usize];
    }
    crc
}

#[derive(Debug, Clone, Copy, Default)]
pub struct CanTelemetryFrame {
    pub timestamp_us: u32,
    pub can_id: u32,
    pub dlc: u8,
    pub data: [u8; 8],
    pub tec: u8,
    pub rec: u8,
    pub esr: u32,
}

pub const SOF1: u8 = 0xAA;
pub const SOF2: u8 = 0x55;
pub const MAX_PAYLOAD: usize = 255;

#[derive(Debug, Clone, Copy)]
pub enum DecodedPacket {
    CanFrame(CanTelemetryFrame),
    Telemetry(TelemetryPoint),
}

pub struct NatskaPacketParser {
    pub state: NatskaRxState,
    pub cmd: u8,
    pub len: usize,
    pub payload_idx: usize,
    pub payload: [u8; MAX_PAYLOAD],
    pub crc_lo: u8,
    pub crc_errors: u64,
    pub frames_ok: u64,
}

impl Default for NatskaPacketParser {
    fn default() -> Self {
        Self {
            state: NatskaRxState::NatskaSof1,
            cmd: 0,
            len: 0,
            payload_idx: 0,
            payload: [0; MAX_PAYLOAD],
            crc_lo: 0,
            crc_errors: 0,
            frames_ok: 0,
        }
    }
}

impl NatskaPacketParser {
    pub fn feed_byte(&mut self, byte: u8) -> Option<DecodedPacket> {
        match self.state {
            NatskaRxState::NatskaSof1 => {
                if byte == SOF1 {
                    self.state = NatskaRxState::NatskaSof2;
                }
                None
            }
            NatskaRxState::NatskaSof2 => {
                if byte == SOF2 {
                    self.state = NatskaRxState::NatskaCmd;
                } else if byte == SOF1 {
                    self.state = NatskaRxState::NatskaSof2;
                } else {
                    self.state = NatskaRxState::NatskaSof1;
                }
                None
            }
            NatskaRxState::NatskaCmd => {
                self.cmd = byte;
                self.state = NatskaRxState::NatskaLength;
                None
            }
            NatskaRxState::NatskaLength => {
                self.len = byte as usize;
                self.payload_idx = 0;
                if self.len == 0 {
                    self.state = NatskaRxState::NatskaCrcLo;
                } else {
                    self.state = NatskaRxState::NatskaPayload;
                }
                None
            }
            NatskaRxState::NatskaPayload => {
                self.payload[self.payload_idx] = byte;
                self.payload_idx += 1;
                if self.payload_idx >= self.len {
                    self.state = NatskaRxState::NatskaCrcLo;
                }
                None
            }
            NatskaRxState::NatskaCrcLo => {
                self.crc_lo = byte;
                self.state = NatskaRxState::NatskaCrcHi;
                None
            }
            NatskaRxState::NatskaCrcHi => {
                let rx_crc = u16::from_le_bytes([self.crc_lo, byte]);
                let mut check_buf = Vec::with_capacity(2 + self.len);
                check_buf.push(self.cmd);
                check_buf.push(self.len as u8);
                check_buf.extend_from_slice(&self.payload[..self.len]);
                let calc_crc = crc16_lookup(&check_buf);

                self.state = NatskaRxState::NatskaSof1;
                if rx_crc == calc_crc {
                    self.frames_ok += 1;
                    decode_payload(self.cmd, &self.payload[..self.len])
                } else {
                    self.crc_errors += 1;
                    None
                }
            }
        }
    }
}

fn decode_payload(cmd: u8, p: &[u8]) -> Option<DecodedPacket> {
    match cmd {
        // Example CAN frame layout: timestamp_us(4), can_id(4), dlc(1), data[8](8), tec(1), rec(1), esr(4) = 23 bytes
        0x01 if p.len() >= 23 => {
            let mut data = [0u8; 8];
            data.copy_from_slice(&p[9..17]);
            Some(DecodedPacket::CanFrame(CanTelemetryFrame {
                timestamp_us: u32::from_le_bytes([p[0], p[1], p[2], p[3]]),
                can_id: u32::from_le_bytes([p[4], p[5], p[6], p[7]]),
                dlc: p[8].min(8),
                data,
                tec: p[17],
                rec: p[18],
                esr: u32::from_le_bytes([p[19], p[20], p[21], p[22]]),
            }))
        }
        _ => None,
    }
}