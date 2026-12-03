pub(crate) struct GearTeeth {
    pub sun: u16,
    pub planet: u16,
    pub ring: u16,
}

impl Default for GearTeeth {
    fn default() -> Self {
        Self {
            sun: 36,
            planet: 18,
            ring: 72,
        }
    }
}
