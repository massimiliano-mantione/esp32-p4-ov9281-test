//! The `f32` methods that `core` lacks (they live in `std`), through libm.

pub trait F32Ext {
    fn sqrt(self) -> f32;
    fn floor(self) -> f32;
    fn ceil(self) -> f32;
    fn round(self) -> f32;
    fn sin(self) -> f32;
}

impl F32Ext for f32 {
    fn sqrt(self) -> f32 {
        libm::sqrtf(self)
    }

    fn floor(self) -> f32 {
        libm::floorf(self)
    }

    fn ceil(self) -> f32 {
        libm::ceilf(self)
    }

    fn round(self) -> f32 {
        libm::roundf(self)
    }

    fn sin(self) -> f32 {
        libm::sinf(self)
    }
}
