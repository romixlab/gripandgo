//! The template the model of a C solver's settings is built from: an API of one property per kind, whose types the
//! model takes with the field's bounds put in.

use super::Field;
use crate::abi::SettingKind;
use ww_api::prelude::*;
use ww_numeric::NumericValue;
use ww_quantity::{DynQuantity, fixed_of};
use ww_self::{
    ApiBundleOwned, ApiItemKindOwned, ApiItemOwned, ApiLevelLocationOwned, ApiLevelOwned,
    FieldsValueOwned, GenericArgOwned, TypeLocationOwned, TypeOwned, ValueOwned, VariantOwned,
};
use ww_si::prefix::{Micro, Milli};
use ww_si::units::{self, Meter};
use ww_si::{Fixed, Range};

// SOURCE_BUNDLE: the template's bundle, every definition in-line
ww_api::source_bundle!();

/// One property of each kind of `MmSettingKind`, the quantities as `mm_api` has them, in `int32_t`.
#[ww_api_root]
#[effect(edit)]
pub trait CSettingKinds {
    property!(rw switch: bool);
    property!(rw count: i32);
    property!(rw choice: Choice);
    property!(rw length: Fixed<Meter, Micro, i32, Range<0, 1>>);
    property!(rw speed: Fixed<units::Speed, Micro, i32, Range<0, 1>>);
    property!(rw accel: Fixed<units::Acceleration, Milli, i32, Range<0, 1>>);
    property!(rw angle: Fixed<units::Radian, Micro, i32, Range<0, 1>>);
    property!(rw yaw_rate: Fixed<units::AngularVelocity, Micro, i32, Range<0, 1>>);
    property!(rw period: Fixed<units::Second, Micro, i32, Range<0, 1>>);
    property!(rw ratio: Fixed<units::Ratio, Milli, i32, Range<0, 1>>);
}

/// A choice: the model replaces its variants with the field's names.
#[derive_shrink_wrap(borrowed, derive(Debug, PartialEq, Eq, Clone, Copy), ww_repr = nib)]
pub enum Choice {
    One,
}

/// The template's bundle, decoded: its one trait holds a property of each kind.
pub(crate) struct Template {
    bundle: ApiBundleOwned,
}

pub(crate) fn template() -> Template {
    Template {
        bundle: ApiBundleOwned::from_ww_bytes_owned(SOURCE_BUNDLE)
            .expect("the template's own bundle decodes"),
    }
}

/// The template property of a kind.
fn ident_of(kind: SettingKind) -> &'static str {
    match kind {
        SettingKind::Bool => "switch",
        SettingKind::Count => "count",
        SettingKind::Choice => "choice",
        SettingKind::Length => "length",
        SettingKind::Speed => "speed",
        SettingKind::Accel => "accel",
        SettingKind::Angle => "angle",
        SettingKind::YawRate => "yaw_rate",
        SettingKind::Period => "period",
        SettingKind::Ratio => "ratio",
    }
}

impl Template {
    fn level(&self) -> Option<&ApiLevelOwned> {
        match self.bundle.traits.first()? {
            ApiLevelLocationOwned::InLine { level, .. } => Some(level),
            _ => None,
        }
    }

    /// The template's property of `kind`.
    fn item(&self, kind: SettingKind) -> Option<&ApiItemOwned> {
        self.level()?
            .items
            .iter()
            .find(|item| item.ident == ident_of(kind))
    }
}

/// One field of the model: its kind and bounds, as checked.
pub(crate) struct Spec<'f> {
    pub(crate) field: &'f Field,
    pub(crate) kind: SettingKind,
    pub(crate) min: i32,
    pub(crate) max: i32,
}

/// The model of the settings `specs` of the solver `name`: an API root of one
/// `rw` property per field, its id the field's index. A quantity's type is the template's with the field's bounds
/// as its `Range`; a choice's an enum of its names.
///
/// # Errors
///
/// The template lacks a kind's property, or a property's type is not as the template declares it.
pub(crate) fn model(
    template: &Template,
    name: &str,
    specs: &[Spec<'_>],
) -> Result<ApiBundleOwned, String> {
    let mut bundle = template.bundle.clone();
    let mut items = Vec::with_capacity(specs.len());
    for (id, spec) in specs.iter().enumerate() {
        let mut item = template
            .item(spec.kind)
            .ok_or_else(|| format!("the template has no property `{}`", ident_of(spec.kind)))?
            .clone();
        let ApiItemKindOwned::Property { ty, .. } = &mut item.kind else {
            return Err(format!(
                "the template's `{}` is no property",
                ident_of(spec.kind)
            ));
        };
        match spec.kind {
            SettingKind::Bool | SettingKind::Count => {}
            SettingKind::Choice => *ty = choice_type(&mut bundle, ty, spec)?,
            _ => bound(ty, spec)?,
        }
        item.id = UNib32(u32::try_from(id).ok().ok_or("too many settings")?);
        item.ident.clone_from(&spec.field.name);
        item.docs = docs_of(spec);
        items.push(item);
    }
    let crate_id = crate_id_of(name);
    if let Some(own) = bundle.ext_crates.first_mut() {
        own.crate_id.clone_from(&crate_id);
    }
    bundle.root = ApiLevelOwned {
        docs: vec![format!("The settings of {name}.")],
        crate_idx: UNib32(0),
        trait_name: crate_id,
        items,
        compact_id: None,
        meta: None,
    };
    bundle.traits = vec![];
    Ok(bundle)
}

/// `model` as a client reads it, its generic types instantiated ([`ww_self::generics::prepare`]), and the type of each
/// property in it: what values are made and read with.
///
/// # Errors
///
/// The model is malformed.
pub(crate) fn prepared(model: &ApiBundleOwned) -> Result<(ApiBundleOwned, Vec<TypeOwned>), String> {
    let mut bundle = model.clone();
    ww_self::generics::prepare(&mut bundle).map_err(|e| format!("{e:#}"))?;
    let types = bundle
        .root
        .items
        .iter()
        .map(|item| match &item.kind {
            ApiItemKindOwned::Property { ty, .. } => Ok(ty.clone()),
            _ => Err(format!("`{}` is no property", item.ident)),
        })
        .collect::<Result<_, _>>()?;
    Ok((bundle, types))
}

/// The field's doc lines, a count's bounds after them: its type can't carry them.
fn docs_of(spec: &Spec<'_>) -> Vec<String> {
    let mut docs: Vec<String> = spec.field.doc.lines().map(str::to_owned).collect();
    if spec.kind == SettingKind::Count {
        if !docs.is_empty() {
            docs.push(String::new());
        }
        docs.push(format!("From {} to {}.", spec.min, spec.max));
    }
    docs
}

/// A crate name for the solver `name`: lowercase, every other character an underscore.
fn crate_id_of(name: &str) -> String {
    let id: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() {
                c.to_ascii_lowercase()
            } else {
                '_'
            }
        })
        .collect();
    if id.starts_with(|c: char| c.is_ascii_alphabetic()) {
        id
    } else {
        format!("solver_{id}")
    }
}

/// Puts the field's bounds into the `Range` of the `Fixed` `ty`, its last argument.
fn bound(ty: &mut TypeOwned, spec: &Spec<'_>) -> Result<(), String> {
    let TypeOwned::Instance { args, .. } = ty else {
        return Err(format!("`{}` is no `Fixed`", ident_of(spec.kind)));
    };
    let Some(GenericArgOwned::Type(TypeOwned::Instance { args: bounds, .. })) = args.last_mut()
    else {
        return Err(format!("`{}` has no `Range`", ident_of(spec.kind)));
    };
    let [min, max] = bounds.as_mut_slice() else {
        return Err(format!(
            "the `Range` of `{}` has no MIN and MAX",
            ident_of(spec.kind)
        ));
    };
    *min = GenericArgOwned::Const(ValueOwned::Numeric(NumericValue::I64(i64::from(spec.min))));
    *max = GenericArgOwned::Const(ValueOwned::Numeric(NumericValue::I64(i64::from(spec.max))));
    Ok(())
}

/// A new enum in `bundle` of the field's choices, the template's `Choice` with its variants replaced.
fn choice_type(
    bundle: &mut ApiBundleOwned,
    ty: &TypeOwned,
    spec: &Spec<'_>,
) -> Result<TypeOwned, String> {
    let TypeOwned::OutOfLine { type_idx } = ty else {
        return Err("`choice` is no enum".to_owned());
    };
    let mut location = usize::try_from(type_idx.0)
        .ok()
        .and_then(|i| bundle.types.get(i))
        .cloned()
        .ok_or_else(|| "`choice` has no type".to_owned())?;
    let TypeLocationOwned::InLine {
        ty: TypeOwned::Enum(item),
        ..
    } = &mut location
    else {
        return Err("`choice` is no enum".to_owned());
    };
    item.ident = camel(&spec.field.name);
    item.docs = vec![];
    item.path = None;
    item.variants = spec
        .field
        .choices
        .iter()
        .enumerate()
        .map(|(i, choice)| VariantOwned {
            docs: vec![],
            ident: choice.clone(),
            fields: ww_self::FieldsOwned::Unit,
            discriminant: UNib32(u32::try_from(i).unwrap_or(u32::MAX)),
            since: None,
        })
        .collect();
    let index = u32::try_from(bundle.types.len())
        .ok()
        .ok_or("too many types")?;
    bundle.types.push(location);
    Ok(TypeOwned::OutOfLine {
        type_idx: UNib32(index),
    })
}

/// `per_cell_braking` as `PerCellBraking`.
fn camel(name: &str) -> String {
    name.split('_')
        .filter(|part| !part.is_empty())
        .map(|part| {
            let mut chars = part.chars();
            chars
                .next()
                .map(|first| first.to_ascii_uppercase().to_string() + chars.as_str())
                .unwrap_or_default()
        })
        .collect()
}

/// The value of `ty` the field's number `raw` is.
pub(crate) fn value_of(ty: &TypeOwned, bundle: &ApiBundleOwned, raw: i64) -> Option<ValueOwned> {
    if let Some(variants) = variants_of(ty, bundle) {
        let variant = variants
            .iter()
            .find(|v| i64::from(v.discriminant.0) == raw)?;
        return Some(ValueOwned::Enum {
            variant: variant.ident.clone(),
            fields: FieldsValueOwned::Unit,
        });
    }
    match ty {
        TypeOwned::Bool => Some(ValueOwned::Bool(raw != 0)),
        TypeOwned::NumericAny(_) => Some(ValueOwned::Numeric(NumericValue::I32(
            i32::try_from(raw).ok()?,
        ))),
        _ => {
            let fixed = fixed_of(ty, bundle)?;
            let quantity = DynQuantity {
                prefix: fixed.prefix,
                value: NumericValue::I32(i32::try_from(raw).ok()?),
                unit: fixed.unit,
                storage: Some(fixed.storage),
                origin: None,
            };
            quantity.to_value(ty, bundle).ok()
        }
    }
}

/// The field's number `value` of `ty` is.
pub(crate) fn number_of(
    value: &ValueOwned,
    ty: &TypeOwned,
    bundle: &ApiBundleOwned,
) -> Option<i64> {
    if let Some(variants) = variants_of(ty, bundle) {
        let ValueOwned::Enum { variant, .. } = value else {
            return None;
        };
        return variants
            .iter()
            .find(|v| &v.ident == variant)
            .map(|v| i64::from(v.discriminant.0));
    }
    match (ty, value) {
        (TypeOwned::Bool, ValueOwned::Bool(on)) => Some(i64::from(*on)),
        (TypeOwned::NumericAny(_), ValueOwned::Numeric(n)) => {
            n.to_i128().and_then(|n| i64::try_from(n).ok())
        }
        _ => DynQuantity::from_value(value, ty, bundle)?
            .value
            .to_i128()
            .and_then(|n| i64::try_from(n).ok()),
    }
}

/// The variants of `ty`, `None` when it is no enum.
fn variants_of<'b>(ty: &TypeOwned, bundle: &'b ApiBundleOwned) -> Option<&'b [VariantOwned]> {
    let TypeOwned::OutOfLine { type_idx } = ty else {
        return None;
    };
    match bundle.types.get(usize::try_from(type_idx.0).ok()?)? {
        TypeLocationOwned::InLine {
            ty: TypeOwned::Enum(item),
            ..
        } => Some(&item.variants),
        _ => None,
    }
}
