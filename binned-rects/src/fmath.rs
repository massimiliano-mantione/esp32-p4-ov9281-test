//! The `f32` methods that `core` lacks (they live in `std`), through libm.

pub trait F32Ext {
    fn sqrt(self) -> f32;
    fn round(self) -> f32;
    fn sin(self) -> f32;
    fn tan(self) -> f32;
}

impl F32Ext for f32 {
    fn sqrt(self) -> f32 {
        libm::sqrtf(self)
    }

    fn round(self) -> f32 {
        libm::roundf(self)
    }

    fn sin(self) -> f32 {
        libm::sinf(self)
    }

    fn tan(self) -> f32 {
        libm::tanf(self)
    }
}
