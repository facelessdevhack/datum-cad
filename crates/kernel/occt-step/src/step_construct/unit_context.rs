// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct_UnitContext`: the units and the precision of a representation.

use crate::destep::LengthUnit;
use crate::entities::step_basic::*;
use crate::entities::step_geom::{
    GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx, GeometricRepresentationContextAndGlobalUnitAssignedContext,
};
use crate::entities::step_repr::{
    ReprItemAndLengthMeasureWithUnit, ReprItemAndLengthMeasureWithUnitAndQRI, ReprItemAndMeasureWithUnit,
    ReprItemAndPlaneAngleMeasureWithUnit, ReprItemAndPlaneAngleMeasureWithUnitAndQRI, RepresentationContext,
};
use crate::entities::{text, ClassId, EntityClass, Handle, Ref, ToAny};
use crate::error::{OrNull, Result};
use crate::step_data::{MemberClass, SelectMember, StepFactors, StepModel};

/// What was found in a context, in the unit of the program. A factor whose unit was not found (`length_done` and the like)
/// is what OCCT takes instead: the unit of the program, degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnitContext {
    pub length_factor: f64,
    pub plane_angle_factor: f64,
    pub solid_angle_factor: f64,
    pub area_factor: f64,
    pub volume_factor: f64,
    /// The largest number if there is none (`has_uncertainty`).
    pub uncertainty: f64,
    pub length_done: bool,
    pub plane_angle_done: bool,
    pub solid_angle_done: bool,
    pub area_done: bool,
    pub volume_done: bool,
    pub has_uncertainty: bool,
}

impl Default for UnitContext {
    fn default() -> Self {
        Self {
            length_factor: 0.,
            plane_angle_factor: 0.,
            solid_angle_factor: 0.,
            area_factor: 0.,
            volume_factor: 0.,
            uncertainty: f64::MAX,
            length_done: false,
            plane_angle_done: false,
            solid_angle_done: false,
            area_done: false,
            volume_done: false,
            has_uncertainty: false,
        }
    }
}

impl UnitContext {
    /// `Init` and `Value`: the context of what is written, with the unit of the parameters.
    pub fn make(
        model: &mut StepModel,
        tol3d: f64,
        factors: &StepFactors,
    ) -> Ref<GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx> {
        let milli = Some(SiPrefix::Milli);
        // The prefix of the metre, or the name of the unit and what it is in millimetres.
        let (prefix, converted) = match model.parameters.write_unit {
            LengthUnit::Inch => (milli, Some(("INCH", 25.4))),
            LengthUnit::Millimeter => (milli, None),
            LengthUnit::Foot => (milli, Some(("FOOT", 304.8))),
            LengthUnit::Mile => (milli, Some(("MILE", 1609344.))),
            LengthUnit::Meter => (None, None),
            LengthUnit::Kilometer => (Some(SiPrefix::Kilo), None),
            LengthUnit::Mil => (milli, Some(("MIL", 0.0254))),
            LengthUnit::Micron => (Some(SiPrefix::Micro), None),
            LengthUnit::Centimeter => (Some(SiPrefix::Centi), None),
            LengthUnit::Microinch => (milli, Some(("MICROINCH", 0.0000254))),
        };
        let si = |prefix, name| SiUnit { base: NamedUnit::default(), prefix, name };
        let metre = model.make(SiUnitAndLengthUnit { base: si(prefix, SiUnitName::Metre) });
        let length: Ref<NamedUnit> = if let Some((name, scale)) = converted {
            let value = model.make(SelectMember::named_real(MemberClass::Measure, "LENGTH_UNIT", scale));
            let base = MeasureWithUnit { value_component: Some(value), unit_component: Unit(metre.to_any()) };
            let measure = model.make(LengthMeasureWithUnit { base });
            let exponents = model.make(DimensionalExponents { length_exponent: 1., ..Default::default() });
            let base = NamedUnit { dimensions: Some(exponents) };
            let base = ConversionBasedUnit { base, name: text(name), conversion_factor: measure.to_any() };
            model.make(ConversionBasedUnitAndLengthUnit { base }).into()
        } else {
            metre.into()
        };
        let radian = model.make(SiUnitAndPlaneAngleUnit { base: si(None, SiUnitName::Radian) });
        let steradian = model.make(SiUnitAndSolidAngleUnit { base: si(None, SiUnitName::Steradian) });

        let value = SelectMember::named_real(MemberClass::Measure, "LENGTH_MEASURE", tol3d / factors.length_factor);
        let value = model.make(value);
        let tolerance = model.make(UncertaintyMeasureWithUnit {
            base: MeasureWithUnit { value_component: Some(value), unit_component: Unit(length.to_any()) },
            name: text("distance_accuracy_value"),
            description: text("confusion accuracy"),
        });
        model.make(GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx {
            base: RepresentationContext {
                context_identifier: text("Context #1"),
                context_type: text("3D Context with UNIT and UNCERTAINTY"),
            },
            coordinate_space_dimension: 3,
            uncertainty: vec![Some(tolerance)],
            units: vec![Some(length), Some(radian.into()), Some(steradian.into())],
        })
    }

    /// The units of a context (`GlobalUnitAssignedContext()` with `Units()`). `None`: it is of a class that has none, or a
    /// part of its record has the wrong number of parameters, after which OCCT gives it up.
    pub fn units(model: &StepModel, context: Handle<RepresentationContext>) -> Option<&[Handle<NamedUnit>]> {
        let units = if let Some(c) = model.get::<GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx>(context) {
            &c.units
        } else {
            &model.get::<GeometricRepresentationContextAndGlobalUnitAssignedContext>(context)?.units
        };
        // The part with these two is the last one.
        let last = &model[context?];
        (last.context_identifier.is_some() || last.context_type.is_some()).then_some(units)
    }

    /// The precisions of a context (`GlobalUncertaintyAssignedContext()` with `Uncertainty()`).
    pub fn uncertainties(
        model: &StepModel,
        context: Handle<RepresentationContext>,
    ) -> Option<&[Handle<UncertaintyMeasureWithUnit>]> {
        Some(&model.get::<GeomRepContextAndGlobUnitAssCtxAndGlobUncertaintyAssCtx>(context)?.uncertainty)
    }

    /// `ComputeFactors`: reads all units of a context, see [`UnitContext::units`]. The status of the last one says what is
    /// wrong, see [`UnitContext::status_message`].
    pub fn compute_factors(
        &mut self,
        model: &StepModel,
        units: Option<&[Handle<NamedUnit>]>,
        factors: &StepFactors,
    ) -> Result<i32> {
        self.length_factor = 1.;
        self.solid_angle_factor = 1.;
        self.plane_angle_factor = std::f64::consts::PI / 180.;
        self.length_done = false;
        self.plane_angle_done = false;
        self.solid_angle_done = false;
        let Some(units) = units else { return Ok(1) };
        let mut status = 0;
        for &unit in units {
            status = self.compute_factors_of_unit(model, unit, factors)?;
        }
        Ok(status)
    }

    /// Each measure must agree with the unit it defines. The writer also emits bare numbers in typed measures.
    fn same_measure(kind: ClassId, name: &str, length: bool) -> bool {
        let generic = matches!(kind, MeasureWithUnit::CLASS | UncertaintyMeasureWithUnit::CLASS
            | ReprItemAndMeasureWithUnit::CLASS);
        if length {
            let typed = matches!(kind, LengthMeasureWithUnit::CLASS | ReprItemAndLengthMeasureWithUnit::CLASS
                | ReprItemAndLengthMeasureWithUnitAndQRI::CLASS);
            (typed || generic) && matches!(name, "" | "LENGTH_MEASURE" | "POSITIVE_LENGTH_MEASURE")
        } else {
            let typed = matches!(kind, PlaneAngleMeasureWithUnit::CLASS | ReprItemAndPlaneAngleMeasureWithUnit::CLASS
                | ReprItemAndPlaneAngleMeasureWithUnitAndQRI::CLASS);
            (typed || generic) && matches!(name, "" | "PLANE_ANGLE_MEASURE" | "POSITIVE_PLANE_ANGLE_MEASURE")
        }
    }

    /// Follow measures in the same dimension to their SI unit. The caller converts metres to model units once.
    fn conversion(model: &StepModel, mut unit: Ref<NamedUnit>) -> Result<(f64, i32)> {
        let length = model.is_kind(unit, ConversionBasedUnitAndLengthUnit::CLASS);
        let angle = model.is_kind(unit, ConversionBasedUnitAndPlaneAngleUnit::CLASS);
        let mut scale = 1.;
        // Bound the work even when the measures lead back to a unit already visited.
        const MAX_CONVERSIONS: usize = 64;
        for _ in 0..MAX_CONVERSIONS {
            let Some(cbu) = model.get::<ConversionBasedUnit>(unit) else { return Ok((0., 3)) };
            let factor = cbu.conversion_factor.or_null("the conversion factor of a unit")?;
            let (value, target) = if let Some(m) = model.get::<MeasureWithUnit>(factor) {
                (m.value_component, m.unit_component)
            } else if let Some(m) = model.get::<ReprItemAndMeasureWithUnit>(factor) {
                (m.value_component, m.unit_component)
            } else {
                return Ok((0., -1));
            };
            let Some(value) = value else { return Ok((0., -1)) };
            let measure = &model[value];
            if (length || angle) && !Self::same_measure(model.class_of(factor), measure.name(), length) {
                return Ok((0., if length { 2 } else { 4 }));
            }
            if !measure.real().is_finite() || measure.real() <= 0. {
                return Ok((0., -1));
            }
            scale *= measure.real();
            if let Some(r) = model.cast::<SiUnit>(target) {
                let si = &model[r];
                let kind = model.class_of(r);
                let known = if length {
                    si.name == SiUnitName::Metre && matches!(kind, SiUnit::CLASS | SiUnitAndLengthUnit::CLASS)
                } else if angle {
                    si.name == SiUnitName::Radian && matches!(kind, SiUnit::CLASS | SiUnitAndPlaneAngleUnit::CLASS)
                } else {
                    Self::si_unit_name_factor(si).is_some()
                };
                if !known {
                    return Ok((0., if angle { 12 } else { 11 }));
                }
                scale *= si.prefix.map_or(1., Self::convert_si_prefix);
                return Ok((scale, if scale.is_finite() && scale > 0. { 0 } else { -1 }));
            }
            if !(length && model.is_kind(target, ConversionBasedUnitAndLengthUnit::CLASS)
                || angle && model.is_kind(target, ConversionBasedUnitAndPlaneAngleUnit::CLASS)) {
                return Ok((0., 3));
            }
            unit = model.cast(target).or_null("the unit of a conversion factor")?;
        }
        Ok((0., -1))
    }

    /// `ComputeFactors` for one unit.
    pub fn compute_factors_of_unit(&mut self, model: &StepModel, unit: Handle<NamedUnit>, factors: &StepFactors) -> Result<i32> {
        let Some(unit) = unit else { return Ok(-1) };
        let mut status = 0;
        let parameter = if model.is_kind(unit, ConversionBasedUnit::CLASS) {
            let (scale, code) = Self::conversion(model, unit)?;
            if code != 0 {
                return Ok(code);
            }
            scale
        } else if let Some(si) = model.get::<SiUnit>(unit) {
            match model.class_of(unit) {
                SiUnitAndLengthUnit::CLASS if si.name != SiUnitName::Metre => return Ok(11),
                SiUnitAndPlaneAngleUnit::CLASS if si.name != SiUnitName::Radian => return Ok(12),
                SiUnitAndSolidAngleUnit::CLASS if si.name != SiUnitName::Steradian => return Ok(13),
                _ => {}
            }
            let name_factor = Self::si_unit_name_factor(si);
            if name_factor.is_none() {
                status = 11;
            }
            si.prefix.map_or(1., Self::convert_si_prefix) * name_factor.unwrap_or(1.)
        } else {
            return Ok(0);
        };

        let is = |converted, si| model.is_kind(unit, converted) || model.is_kind(unit, si);
        let length = parameter * 1000. / factors.cascade_unit;
        if is(ConversionBasedUnitAndLengthUnit::CLASS, SiUnitAndLengthUnit::CLASS) {
            self.length_factor = length;
            if self.length_done {
                status = 14;
            }
            self.length_done = true;
        } else if is(ConversionBasedUnitAndPlaneAngleUnit::CLASS, SiUnitAndPlaneAngleUnit::CLASS) {
            self.plane_angle_factor = parameter;
            self.plane_angle_done = true;
        } else if is(ConversionBasedUnitAndSolidAngleUnit::CLASS, SiUnitAndSolidAngleUnit::CLASS) {
            self.solid_angle_factor = parameter;
            self.solid_angle_done = true;
        } else if is(ConversionBasedUnitAndAreaUnit::CLASS, SiUnitAndAreaUnit::CLASS) {
            self.area_done = true;
            self.area_factor = length.powf(2.);
        } else if is(ConversionBasedUnitAndVolumeUnit::CLASS, SiUnitAndVolumeUnit::CLASS) {
            self.volume_done = true;
            self.volume_factor = length.powf(3.);
        }
        Ok(status)
    }

    /// `ComputeTolerance`: the smallest precision of a context, see [`UnitContext::uncertainties`].
    pub fn compute_tolerance(
        &mut self,
        model: &StepModel,
        uncertainties: Option<&[Handle<UncertaintyMeasureWithUnit>]>,
    ) -> i32 {
        self.has_uncertainty = false;
        let Some(uncertainties) = uncertainties else { return 40 };
        for measure in uncertainties.iter().flatten().map(|&u| &model[u].base) {
            let unit = measure.unit_component;
            if model.is_kind(unit, SiUnitAndLengthUnit::CLASS) || model.is_kind(unit, ConversionBasedUnitAndLengthUnit::CLASS) {
                let value = measure.value_component.map_or(0., |v| model[v].real());
                if self.uncertainty > value {
                    self.uncertainty = value;
                }
                self.has_uncertainty = true;
            }
        }
        0
    }

    /// `SiUnitNameFactor`. `None`: a unit that OCCT does not know, for which it takes 1.
    fn si_unit_name_factor(unit: &SiUnit) -> Option<f64> {
        matches!(unit.name, SiUnitName::Metre | SiUnitName::Radian | SiUnitName::Steradian).then_some(1.)
    }

    pub fn status_message(status: i32) -> &'static str {
        match status {
            0 => "",
            1 => "No GlobalUnitAssignedContext, default taken",
            2 => "No LengthMeasureWithUnit, default taken",
            3 => "No SiUnit for LengthMeasure undefined, default taken",
            4 => "No PlaneAngleMeasureWithUnit, default taken",
            5 => "No SiUnit for PlaneAngleMeasure undefined, default taken",
            6 => "No SolidAngleMeasureWithUnit, default taken",
            7 => "No SiUnit for SolidAngleMeasure undefined, default taken",
            11 => "Length Unit not recognized, default taken",
            12 => "Plane Angle Unit not recognized, default taken",
            13 => "Solid Angle Unit not recognized, default taken",
            14 => "At least one unit is twice defined",
            40 => "Bad GlobalUncertaintyAssignedContext, default unit taken",
            _ => "Badly defined units, default taken",
        }
    }

    pub fn convert_si_prefix(prefix: SiPrefix) -> f64 {
        match prefix {
            SiPrefix::Exa => 1e18,
            SiPrefix::Peta => 1e15,
            SiPrefix::Tera => 1e12,
            SiPrefix::Giga => 1e9,
            SiPrefix::Mega => 1e6,
            SiPrefix::Kilo => 1e3,
            SiPrefix::Hecto => 1e2,
            SiPrefix::Deca => 1e1,
            SiPrefix::Deci => 1e-1,
            SiPrefix::Centi => 1e-2,
            SiPrefix::Milli => 1e-3,
            SiPrefix::Micro => 1e-6,
            SiPrefix::Nano => 1e-9,
            SiPrefix::Pico => 1e-12,
            SiPrefix::Femto => 1e-15,
            SiPrefix::Atto => 1e-18,
        }
    }
}
