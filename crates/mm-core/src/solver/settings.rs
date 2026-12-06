//! A solver's settings, as the simulator sees them: the API the solver mounts at the contract's `settings` slot.
//!
//! The simulator learns each setting's name, doc and type from the mounted API's introspection data, and reads its
//! default when it connects. A value is text in both directions: `true`, a variant's name (`Fast`), or a number with
//! its unit (`0.7 m/s`; a number alone is in the setting's unit).

use std::sync::Arc;
use std::time::Duration;
use wire_weaver_client::ww_numeric::{NumericAnyTypeOwned, NumericBaseType};
use wire_weaver_client::ww_self::units::Bound;
use wire_weaver_client::ww_self::{
    ApiBundleOwned, ApiItemKindOwned, FieldsOwned, FieldsValueOwned, PropertyAccess, TypeOwned,
    ValueOwned,
};
use wire_weaver_client::{DynResource, MountView};
use ww_quantity::{DynQuantity, FixedType, fixed_of, parse_quantity_in};

/// What a setting holds, as a form shows it.
#[derive(Clone, Debug, PartialEq)]
pub enum SettingKind {
    /// On or off: a `bool`.
    Switch,
    /// One of these names: an enum of variants without fields.
    Choice(Vec<String>),
    /// A number in `unit`, between `min` and `max` where the type bounds it: a `ww_si` quantity.
    Number {
        /// The symbol written after the number: `m/s`.
        unit: String,
        min: Option<f64>,
        max: Option<f64>,
    },
    /// A whole number without a unit: an integer type.
    Count,
    /// Anything else, written as a Rust expression: a struct, a list.
    Other,
}

/// One setting: a read-write property of the solver's settings API.
#[derive(Clone, Debug, PartialEq)]
pub struct Setting {
    pub name: String,
    /// What the setting does, as the solver documents it; empty without docs.
    pub doc: String,
    pub kind: SettingKind,
    /// The value when the simulator connected, as text.
    pub default: String,
}

/// A setting's value as text, as a run used it.
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct SettingValue {
    pub name: String,
    pub value: String,
}

/// Why a setting could not be read or written.
#[derive(Debug)]
pub enum SettingsError {
    /// The solver has no setting of that name; the names it has.
    Unknown { name: String, known: Vec<String> },
    /// The text is not a value of the setting: why.
    BadValue {
        name: String,
        text: String,
        why: String,
    },
    /// The solver refused the write or read, or the call did not complete: why.
    Call { name: String, why: String },
    /// The solver serves settings this simulator can't read: why.
    Model(String),
}

impl std::fmt::Display for SettingsError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Unknown { name, known } if known.is_empty() => {
                write!(f, "the solver has no setting `{name}`: it has no settings")
            }
            Self::Unknown { name, known } => write!(
                f,
                "the solver has no setting `{name}`; it has {}",
                known.join(", ")
            ),
            Self::BadValue { name, text, why } => {
                write!(f, "`{text}` is not a value of setting `{name}`: {why}")
            }
            Self::Call { name, why } => write!(f, "setting `{name}`: {why}"),
            Self::Model(why) => write!(f, "the solver's settings can't be read: {why}"),
        }
    }
}

impl std::error::Error for SettingsError {}

/// The settings a connected solver serves.
pub struct SolverSettings {
    view: MountView,
    bundle: Arc<ApiBundleOwned>,
    root: DynResource,
    settings: Vec<Setting>,
}

impl SolverSettings {
    /// The settings mounted at `view`, their defaults read now; `None` when nothing is mounted there.
    ///
    /// # Errors
    ///
    /// The mounted API has no introspection data, or a default can't be read.
    pub(crate) fn read(view: MountView, timeout: Duration) -> Result<Option<Self>, SettingsError> {
        if !view.has_learned() {
            return Ok(None);
        }
        let Some(introspect) = view.commander().device_introspect() else {
            return Err(SettingsError::Model(
                "the mounted API sends no introspection data".to_owned(),
            ));
        };
        let mut bundle = introspect.api_bundle;
        // A slot names only the hash of its model without docs, so a cached copy without docs is taken for it:
        // the docs come from the solver itself, which sends them.
        if bundle.root.items.iter().all(|item| item.docs.is_empty())
            && let Ok(Some(sent)) = view
                .commander()
                .introspect()
                .with_timeout(timeout)
                .download_blocking()
        {
            bundle = Arc::new(sent);
        }
        let root = DynResource::root(bundle.clone());
        let mut settings = vec![];
        for item in root.children() {
            let ApiItemKindOwned::Property { ty, access, .. } = &item.kind else {
                continue;
            };
            if !matches!(access, PropertyAccess::ReadWrite { .. }) {
                continue;
            }
            let name = item.ident.clone();
            let resource = child(&root, &name)?;
            let value = resource
                .read_blocking(view.commander(), Some(timeout))
                .map_err(|e| SettingsError::Call {
                    name: name.clone(),
                    why: e.to_string(),
                })?;
            settings.push(Setting {
                default: text_of(&value, ty, &bundle),
                kind: kind_of(ty, &bundle),
                doc: paragraphs(&item.docs),
                name,
            });
        }
        Ok(Some(Self {
            view,
            bundle,
            root,
            settings,
        }))
    }

    /// Every setting, in the order the solver declares them.
    pub fn all(&self) -> &[Setting] {
        &self.settings
    }

    /// The setting called `name`.
    ///
    /// # Errors
    ///
    /// The solver has no such setting.
    pub fn get(&self, name: &str) -> Result<&Setting, SettingsError> {
        self.settings
            .iter()
            .find(|s| s.name == name)
            .ok_or_else(|| self.unknown(name))
    }

    /// The settings API's crate and version, as the solver names it: `rust-reference-solver 0.2.0`.
    pub fn api_name(&self) -> String {
        self.bundle
            .ext_crates
            .first()
            .map_or_else(String::new, |v| {
                let t = &v.version;
                format!("{} {}.{}.{}", v.crate_id, t.major.0, t.minor.0, t.patch.0)
            })
    }

    /// The settings API's bundle, without docs: what a recording keeps to read the values again.
    pub fn bundle(&self) -> &Arc<ApiBundleOwned> {
        &self.bundle
    }

    /// `name`'s value now, as text.
    ///
    /// # Errors
    ///
    /// The solver has no such setting, or the read fails.
    pub fn read_text(&self, name: &str, timeout: Duration) -> Result<String, SettingsError> {
        let (resource, ty) = self.resource(name)?;
        let value = resource
            .read_blocking(self.view.commander(), Some(timeout))
            .map_err(|e| call_error(name, &e))?;
        Ok(text_of(&value, &ty, &self.bundle))
    }

    /// Checks that `text` is a value of `name`, without writing it: the value as the solver would show it.
    ///
    /// # Errors
    ///
    /// The solver has no such setting, or `text` is not a value of it.
    pub fn check(&self, name: &str, text: &str) -> Result<String, SettingsError> {
        let (_, ty) = self.resource(name)?;
        let value = value_of(name, text, &ty, &self.bundle)?;
        Ok(text_of(&value, &ty, &self.bundle))
    }

    /// Writes `text` to `name`.
    ///
    /// # Errors
    ///
    /// The solver has no such setting, `text` is not a value of it, or the solver refuses the write (`Busy` during a
    /// run).
    pub(crate) fn write_text(
        &self,
        name: &str,
        text: &str,
        timeout: Duration,
    ) -> Result<(), SettingsError> {
        let (resource, ty) = self.resource(name)?;
        let value = value_of(name, text, &ty, &self.bundle)?;
        resource
            .write_blocking(self.view.commander(), &value, Some(timeout))
            .map_err(|e| call_error(name, &e))
    }

    fn resource(&self, name: &str) -> Result<(DynResource, TypeOwned), SettingsError> {
        self.get(name)?;
        let resource = child(&self.root, name)?;
        let Some(ApiItemKindOwned::Property { ty, .. }) = resource.item().map(|i| &i.kind) else {
            return Err(SettingsError::Model(format!("`{name}` is not a property")));
        };
        let ty = ty.clone();
        Ok((resource, ty))
    }

    fn unknown(&self, name: &str) -> SettingsError {
        SettingsError::Unknown {
            name: name.to_owned(),
            known: self.settings.iter().map(|s| s.name.clone()).collect(),
        }
    }
}

fn child(root: &DynResource, name: &str) -> Result<DynResource, SettingsError> {
    root.child(name)
        .map_err(|e| SettingsError::Model(format!("`{name}`: {e}")))
}

fn call_error(name: &str, e: &wire_weaver_client::Error) -> SettingsError {
    SettingsError::Call {
        name: name.to_owned(),
        why: e.to_string(),
    }
}

/// How a form shows a value of `ty`.
fn kind_of(ty: &TypeOwned, bundle: &ApiBundleOwned) -> SettingKind {
    if matches!(ty, TypeOwned::Bool) {
        return SettingKind::Switch;
    }
    if let Some(fixed) = fixed_of(ty, bundle) {
        let end = |b: Option<Bound>| {
            b.map(|b| match b {
                Bound::Int(i) => fixed.prefix.scale_f64(i as f64),
                Bound::Float(x) => fixed.prefix.scale_f64(x),
            })
        };
        return SettingKind::Number {
            unit: fixed.unit.symbol(),
            min: end(fixed.storage.bounds.min),
            max: end(fixed.storage.bounds.max),
        };
    }
    if let Some(variants) = unit_variants(ty, bundle) {
        return SettingKind::Choice(variants);
    }
    if is_integer(ty) {
        return SettingKind::Count;
    }
    SettingKind::Other
}

/// Whether `ty` is a plain integer.
fn is_integer(ty: &TypeOwned) -> bool {
    matches!(ty, TypeOwned::NumericAny(n) if !matches!(n, NumericAnyTypeOwned::Base(NumericBaseType::F32 | NumericBaseType::F64)))
}

/// The variants of `ty` when it is an enum whose variants have no fields.
fn unit_variants(ty: &TypeOwned, bundle: &ApiBundleOwned) -> Option<Vec<String>> {
    let def = match ty {
        TypeOwned::OutOfLine { type_idx } => bundle.get_ty(type_idx.0).ok()?.0,
        ty => ty,
    };
    let TypeOwned::Enum(e) = def else {
        return None;
    };
    e.variants
        .iter()
        .map(|v| matches!(v.fields, FieldsOwned::Unit).then(|| v.ident.clone()))
        .collect()
}

/// `value` as text: `true`, `Fast`, `0.7 m/s`.
fn text_of(value: &ValueOwned, ty: &TypeOwned, bundle: &ApiBundleOwned) -> String {
    if let Some(fixed) = fixed_of(ty, bundle)
        && let Some(q) = DynQuantity::from_value(value, ty, bundle)
    {
        return format!("{} {}", q.to_f64(), fixed.unit.symbol());
    }
    match value {
        ValueOwned::Bool(b) => b.to_string(),
        ValueOwned::Enum {
            variant,
            fields: FieldsValueOwned::Unit,
        } => variant.clone(),
        ValueOwned::Numeric(n) if is_integer(ty) => n
            .to_i128()
            .map_or_else(|| format!("{n:?}"), |n| n.to_string()),
        other => format!("{other:?}"),
    }
}

/// `text` as a value of `ty`: a quantity with or without its unit, or a Rust expression.
fn value_of(
    name: &str,
    text: &str,
    ty: &TypeOwned,
    bundle: &ApiBundleOwned,
) -> Result<ValueOwned, SettingsError> {
    let bad = |why: String| SettingsError::BadValue {
        name: name.to_owned(),
        text: text.to_owned(),
        why,
    };
    match fixed_of(ty, bundle) {
        Some(fixed) => quantity_value(text, &fixed, ty, bundle).map_err(bad),
        None => wire_weaver_client::expr::parse_value(text.trim(), ty, bundle)
            .map_err(|e| bad(format!("{e:#}"))),
    }
}

/// `text`, a number in `fixed`'s unit with or without the unit's symbol, as a value of `ty`, checked against its
/// bounds.
fn quantity_value(
    text: &str,
    fixed: &FixedType,
    ty: &TypeOwned,
    bundle: &ApiBundleOwned,
) -> Result<ValueOwned, String> {
    let symbol = fixed.unit.symbol();
    let text = text.trim();
    let bare = text.parse::<f64>().is_ok();
    let with_unit = if bare {
        format!("{text} {symbol}")
    } else {
        text.to_owned()
    };
    let q = parse_quantity_in(&with_unit, Some(&fixed.unit), None)?;
    q.to_value(ty, bundle)
}

/// Doc comment lines as text: a line break inside a paragraph is a space, an empty line ends the paragraph.
fn paragraphs(lines: &[String]) -> String {
    let mut text = String::new();
    for line in lines.iter().map(|line| line.trim()) {
        if line.is_empty() {
            if !text.is_empty() && !text.ends_with('\n') {
                text.push('\n');
            }
        } else {
            if !text.is_empty() && !text.ends_with('\n') {
                text.push(' ');
            }
            text.push_str(line);
        }
    }
    text.trim_end().to_owned()
}
