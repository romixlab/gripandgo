//! A C solver's settings: the table `mm_settings` returns, checked, and served at the contract's `settings` slot
//! from a model built from it.
//!
//! The model is an API root of one `rw` property per field. A quantity's property type is the `ww_si` `Fixed` of
//! its kind with the field's `min` and `max` as its `Range`, taken from the template API [`kinds::CSettingKinds`]
//! with the bounds put in; a `bool` is a `bool`, a count an `i32` and a choice an enum of the names. Reads and
//! writes go to the solver's own struct, which the solver reads in `mm_init`.

use crate::abi::SettingKind;
use crate::library::Values;
use micromouse_sdk::settings::Module;
use std::collections::HashSet;
use std::fmt;
use ww_device::mount::{ModelModule, PropertyRefusal, PropertyTable};
use ww_self::{ApiBundleOwned, TypeOwned, ValueOwned};

/// One entry of the table, as the library wrote it.
#[derive(Debug, Clone)]
pub(crate) struct Field {
    pub(crate) name: String,
    pub(crate) doc: String,
    pub(crate) kind: u32,
    pub(crate) offset: u32,
    pub(crate) min: i32,
    pub(crate) max: i32,
    pub(crate) choices: Vec<String>,
}

/// What is wrong with a library's settings table; each names the setting.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum TableError {
    /// The table has settings but its struct or its entries are null.
    Null,
    /// Entry `0` has no name.
    Unnamed(usize),
    /// A name is not an identifier.
    Name { name: String },
    /// Two settings have this name.
    Twice { name: String },
    /// The kind is no `MmSettingKind`.
    Kind { name: String, kind: u32 },
    /// The field does not fit in the struct.
    Offset { name: String },
    /// `min` is above `max`.
    Range { name: String },
    /// The default, the field's value at load, is not a value of the setting.
    Default { name: String, value: String },
    /// A CHOICE has no choices, more than 255, or one that is not an identifier; another kind has choices.
    Choices { name: String },
    /// The model built from the table is refused: why.
    Model(String),
}

impl fmt::Display for TableError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Null => f.write_str("its values or its settings are NULL"),
            Self::Unnamed(i) => write!(f, "setting {i} has no name"),
            Self::Name { name } => write!(f, "`{name}` is not an identifier"),
            Self::Twice { name } => write!(f, "`{name}` is declared twice"),
            Self::Kind { name, kind } => {
                write!(f, "`{name}` has kind {kind}, which is no MmSettingKind")
            }
            Self::Offset { name } => write!(f, "`{name}` lies outside the settings struct"),
            Self::Range { name } => write!(f, "`{name}` has its min above its max"),
            Self::Default { name, value } => {
                write!(
                    f,
                    "`{name}` starts at {value}, which is not one of its values"
                )
            }
            Self::Choices { name } => write!(
                f,
                "`{name}`: a CHOICE takes 1 to 255 choices, each an identifier, and no other kind takes any"
            ),
            Self::Model(why) => write!(f, "its model is refused: {why}"),
        }
    }
}

impl std::error::Error for TableError {}

/// A checked field: where it lies and what it holds.
#[derive(Debug, Clone)]
struct Checked {
    kind: SettingKind,
    offset: usize,
    min: i32,
    max: i32,
    choices: usize,
    /// The property's type in the model, set once the model is built.
    ty: TypeOwned,
}

/// The settings of a library, served from its struct.
pub(crate) struct Served(ModelModule<Table>);

impl Served {
    /// The served settings as the SDK takes them.
    pub(crate) fn module(&mut self) -> &mut dyn Module {
        &mut self.0
    }
}

/// The struct and its fields, by the property's id: the id is the field's index.
struct Table {
    values: Values,
    fields: Vec<Checked>,
    bundle: ApiBundleOwned,
}

/// The settings `fields` of the struct `values` of the solver `name`, checked and served.
///
/// # Errors
///
/// The table is broken: a name, kind, offset, range, default or choice is wrong.
pub(crate) fn serve(
    name: &str,
    values: Values,
    mut fields: Vec<Field>,
) -> Result<Served, TableError> {
    let template = kinds::template();
    let mut seen = HashSet::new();
    let mut checked = Vec::with_capacity(fields.len());
    for field in &mut fields {
        let c = check(field, &values)?;
        field.name = setting_name(c.kind, &field.name);
        if !seen.insert(field.name.clone()) {
            return Err(TableError::Twice {
                name: field.name.clone(),
            });
        }
        checked.push(c);
    }
    let specs: Vec<_> = fields
        .iter()
        .zip(&checked)
        .map(|(field, c)| kinds::Spec {
            field,
            kind: c.kind,
            min: c.min,
            max: c.max,
        })
        .collect();
    let model = kinds::model(&template, name, &specs).map_err(TableError::Model)?;
    let (bundle, types) = kinds::prepared(&model).map_err(TableError::Model)?;
    for (c, ty) in checked.iter_mut().zip(types) {
        c.ty = ty;
    }
    let table = Table {
        values,
        fields: checked,
        bundle,
    };
    let module = ModelModule::new(model, table).map_err(|e| TableError::Model(e.to_string()))?;
    Ok(Served(module))
}

/// The setting's name for the field `field` of `kind`: the field's, without the unit its kind names last.
fn setting_name(kind: SettingKind, field: &str) -> String {
    kind.unit_suffix()
        .and_then(|suffix| field.strip_suffix(suffix))
        .filter(|name| is_identifier(name))
        .unwrap_or(field)
        .to_owned()
}

fn is_identifier(s: &str) -> bool {
    let mut chars = s.chars();
    chars
        .next()
        .is_some_and(|c| c.is_ascii_alphabetic() || c == '_')
        && chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
}

fn check(field: &Field, values: &Values) -> Result<Checked, TableError> {
    let name = || field.name.clone();
    if !is_identifier(&field.name) {
        return Err(TableError::Name { name: name() });
    }
    let kind = SettingKind::of(field.kind).ok_or_else(|| TableError::Kind {
        name: name(),
        kind: field.kind,
    })?;
    let offset = usize::try_from(field.offset)
        .ok()
        .ok_or_else(|| TableError::Offset { name: name() })?;
    let bytes = values
        .read(offset, kind.size())
        .ok_or_else(|| TableError::Offset { name: name() })?;
    let choice = kind == SettingKind::Choice;
    if choice == field.choices.is_empty()
        || field.choices.len() > crate::abi::MM_SETTING_CHOICES_MAX
        || !field.choices.iter().all(|c| is_identifier(c))
        || field.choices.iter().collect::<HashSet<_>>().len() != field.choices.len()
    {
        return Err(TableError::Choices { name: name() });
    }
    let (min, max) = match kind {
        SettingKind::Bool => (0, 1),
        SettingKind::Choice => (
            0,
            i32::try_from(field.choices.len()).unwrap_or(i32::MAX) - 1,
        ),
        _ => (field.min, field.max),
    };
    if min > max {
        return Err(TableError::Range { name: name() });
    }
    let value = raw(kind, &bytes);
    if !(i64::from(min)..=i64::from(max)).contains(&value) {
        return Err(TableError::Default {
            name: name(),
            value: value.to_string(),
        });
    }
    Ok(Checked {
        kind,
        offset,
        min,
        max,
        choices: field.choices.len(),
        ty: TypeOwned::Bool,
    })
}

/// The field's bytes as a number: a `bool` or `uint8_t` as 0 to 255, an `int32_t` as itself.
fn raw(kind: SettingKind, bytes: &[u8]) -> i64 {
    match (kind.size(), bytes) {
        (1, [b]) => i64::from(*b),
        (4, &[a, b, c, d]) => i64::from(i32::from_ne_bytes([a, b, c, d])),
        _ => i64::MIN,
    }
}

impl Table {
    fn field(&self, id: u32) -> Result<&Checked, PropertyRefusal> {
        usize::try_from(id)
            .ok()
            .and_then(|i| self.fields.get(i))
            .ok_or(PropertyRefusal::Unimplemented)
    }
}

impl PropertyTable for Table {
    fn read(&self, id: u32, out: &mut Vec<u8>) -> Result<(), PropertyRefusal> {
        let field = self.field(id)?;
        let bytes = self
            .values
            .read(field.offset, field.kind.size())
            .ok_or(PropertyRefusal::Unimplemented)?;
        let value = kinds::value_of(&field.ty, &self.bundle, raw(field.kind, &bytes))
            .ok_or(PropertyRefusal::Unimplemented)?;
        let encoded = value
            .ser_shrink_wrap_dyn(&field.ty, &self.bundle)
            .ok()
            .ok_or(PropertyRefusal::Unimplemented)?;
        out.extend_from_slice(&encoded);
        Ok(())
    }

    fn write(&mut self, id: u32, value: &[u8]) -> Result<(), PropertyRefusal> {
        let field = self.field(id)?.clone();
        let decoded = ValueOwned::des_shrink_wrap_dyn(value, &field.ty, &self.bundle)
            .ok()
            .ok_or(PropertyRefusal::Undecodable)?;
        let n = kinds::number_of(&decoded, &field.ty, &self.bundle)
            .ok_or(PropertyRefusal::Undecodable)?;
        if !(i64::from(field.min)..=i64::from(field.max)).contains(&n)
            || (field.kind == SettingKind::Choice
                && i64::try_from(field.choices).is_ok_and(|count| n >= count))
        {
            return Err(PropertyRefusal::Undecodable);
        }
        let bytes = match field.kind.size() {
            1 => vec![u8::try_from(n).ok().ok_or(PropertyRefusal::Undecodable)?],
            _ => i32::try_from(n)
                .ok()
                .ok_or(PropertyRefusal::Undecodable)?
                .to_ne_bytes()
                .to_vec(),
        };
        if self.values.write(field.offset, &bytes) {
            Ok(())
        } else {
            Err(PropertyRefusal::Unimplemented)
        }
    }
}

pub mod kinds;

#[cfg(test)]
mod tests;
