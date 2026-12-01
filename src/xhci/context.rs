//! Speeds, topology and slot/endpoint context layout (xHCI 1.2, 6.2).

use super::MAX_HUB_DEPTH;
use crate::usb_host::EndpointType;

// ---------------------------------------------------------------------------
// Contexts (xHCI 1.2, 6.2)

/// Speed of a port or device (default protocol speed ids).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Speed {
    /// 1.5 Mbit/s.
    Low,
    /// 12 Mbit/s.
    Full,
    /// 480 Mbit/s.
    High,
    /// 5 Gbit/s.
    Super,
    /// 10 Gbit/s and up.
    SuperPlus,
}

impl Speed {
    /// From a protocol speed id (PORTSC / slot context speed field).
    pub const fn from_id(id: u32) -> Option<Self> {
        match id {
            1 => Some(Speed::Full),
            2 => Some(Speed::Low),
            3 => Some(Speed::High),
            4 => Some(Speed::Super),
            5 => Some(Speed::SuperPlus),
            _ => None,
        }
    }

    /// The protocol speed id.
    pub const fn id(self) -> u32 {
        match self {
            Speed::Full => 1,
            Speed::Low => 2,
            Speed::High => 3,
            Speed::Super => 4,
            Speed::SuperPlus => 5,
        }
    }

    /// Whether this is a USB 3 speed.
    pub const fn is_super(self) -> bool {
        matches!(self, Speed::Super | Speed::SuperPlus)
    }

    /// Default EP0 max packet size before the device descriptor is read.
    pub const fn default_mps0(self) -> u16 {
        match self {
            Speed::Low => 8,
            Speed::Full | Speed::High => 64,
            Speed::Super | Speed::SuperPlus => 512,
        }
    }
}

/// Endpoint context Interval field (period 2^n × 125 µs) for an interrupt
/// endpoint's `bInterval` (Linux `xhci_get_endpoint_interval`).
pub const fn interrupt_interval(speed: Speed, b_interval: u8) -> u8 {
    match speed {
        Speed::Low | Speed::Full => {
            // bInterval in frames (ms): log2(bInterval * 8), 3..=10.
            let frames = if b_interval == 0 {
                1
            } else {
                b_interval as u32
            };
            let exp = 31 - (frames * 8).leading_zeros();
            if exp < 3 {
                3
            } else if exp > 10 {
                10
            } else {
                exp as u8
            }
        }
        _ => {
            let b = if b_interval == 0 { 1 } else { b_interval };
            let e = b - 1;
            if e > 15 { 15 } else { e }
        }
    }
}

/// Endpoint context EP Type.
pub const fn endpoint_type(kind: EndpointType, is_in: bool) -> Option<u32> {
    match (kind, is_in) {
        (EndpointType::Control, _) => Some(4),
        (EndpointType::Bulk, false) => Some(2),
        (EndpointType::Interrupt, false) => Some(3),
        (EndpointType::Bulk, true) => Some(6),
        (EndpointType::Interrupt, true) => Some(7),
        (EndpointType::Isochronous, _) => None,
    }
}

/// The five dwords of an endpoint context (xHCI 1.2, 6.2.3).
pub fn endpoint_context(
    ep_type: u32,
    max_packet: u16,
    max_burst: u8,
    interval: u8,
    dequeue: u64,
) -> [u32; 5] {
    let periodic = ep_type == 3 || ep_type == 7;
    let esit = if periodic {
        max_packet as u32 * (max_burst as u32 + 1)
    } else {
        0
    };
    let avg = match ep_type {
        4 => 8,
        _ if periodic => esit,
        _ => 3072,
    };
    [
        (interval as u32) << 16 | (esit >> 16) << 24,
        3 << 1 | ep_type << 3 | (max_burst as u32) << 8 | (max_packet as u32) << 16,
        dequeue as u32,
        (dequeue >> 32) as u32,
        (avg & 0xFFFF) | (esit & 0xFFFF) << 16,
    ]
}

/// Where a device hangs: root port, route string, transaction translator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Topology {
    /// Root hub port number (1-based).
    pub root_port: u8,
    /// Route string: hub port numbers below the root port, 4 bits per
    /// tier, nearest the root first.
    pub route: u32,
    /// Hub tiers between the root port and the device.
    pub depth: u8,
    /// For low/full-speed devices behind a high-speed hub: (hub slot,
    /// hub port) of the transaction translator.
    pub tt: Option<(u8, u8)>,
}

impl Topology {
    /// A device directly on `root_port`.
    pub const fn root(root_port: u8) -> Self {
        Self {
            root_port,
            route: 0,
            depth: 0,
            tt: None,
        }
    }

    /// The topology of a device on `port` of `hub`, which runs at
    /// `hub_speed` and has slot `hub_slot`; `None` past five tiers.
    pub fn child(&self, hub_slot: u8, hub_speed: Speed, port: u8, speed: Speed) -> Option<Self> {
        if self.depth >= MAX_HUB_DEPTH {
            return None;
        }
        let nibble = port.min(15) as u32;
        let tt = match (hub_speed, speed) {
            (Speed::High, Speed::Low | Speed::Full) => Some((hub_slot, port)),
            _ => self.tt,
        };
        Some(Self {
            root_port: self.root_port,
            route: self.route | nibble << (4 * self.depth as u32),
            depth: self.depth + 1,
            tt,
        })
    }
}

/// Dword 0-2 of a slot context.
pub fn slot_context(topo: Topology, speed: Speed, context_entries: u8) -> [u32; 3] {
    let (tt_slot, tt_port) = topo.tt.unwrap_or((0, 0));
    [
        (topo.route & 0xF_FFFF) | speed.id() << 20 | (context_entries as u32 & 0x1F) << 27,
        (topo.root_port as u32) << 16,
        tt_slot as u32 | (tt_port as u32) << 8,
    ]
}
