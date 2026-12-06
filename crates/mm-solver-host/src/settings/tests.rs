use super::*;

/// A settings struct as a C library keeps it: a `bool`, a CHOICE and three `int32_t`.
#[repr(C)]
struct Struct {
    braking: bool,
    side: u8,
    speed_um_per_s: i32,
    gain: i32,
    period_us: i32,
}

const BRAKING: u32 = 0;
const SIDE: u32 = 1;
const SPEED: u32 = 4;
const GAIN: u32 = 8;
const PERIOD: u32 = 12;

fn field(name: &str, kind: SettingKind, offset: u32, min: i32, max: i32) -> Field {
    Field {
        name: name.to_owned(),
        doc: format!("What {name} does."),
        kind: kind as u32,
        offset,
        min,
        max,
        choices: vec![],
    }
}

fn fields() -> Vec<Field> {
    let mut side = field("side", SettingKind::Choice, SIDE, 0, 0);
    side.choices = vec![
        "left".to_owned(),
        "right".to_owned(),
        "more_open".to_owned(),
    ];
    vec![
        field("braking", SettingKind::Bool, BRAKING, 0, 1),
        side,
        field(
            "speed_um_per_s",
            SettingKind::Speed,
            SPEED,
            200_000,
            2_000_000,
        ),
        field("gain", SettingKind::Count, GAIN, 0, 200),
        field("period_us", SettingKind::Period, PERIOD, 100, 10_000),
    ]
}

fn values() -> Struct {
    Struct {
        braking: true,
        side: 2,
        speed_um_per_s: 700_000,
        gain: 70,
        period_us: 1_000,
    }
}

/// The type of setting `id` in the model.
fn type_of(table: &Table, id: u32) -> &TypeOwned {
    let i = usize::try_from(id).expect("a test's id fits");
    &table
        .fields
        .get(i)
        .expect("the test's table has the setting")
        .ty
}

/// The field `i` of a test's table, to break.
fn at(fields: &mut [Field], i: usize) -> &mut Field {
    fields.get_mut(i).expect("the test's table has the field")
}

/// A change to a test's table.
type Change<'a> = &'a dyn Fn(&mut Vec<Field>);

fn served(values: &mut Struct, fields: Vec<Field>) -> Result<Served, TableError> {
    let ptr = std::ptr::from_mut(values).cast::<u8>();
    serve(
        "Test Solver 2",
        Values::for_test(ptr, size_of::<Struct>()),
        fields,
    )
}

/// The value of setting `id` as the model's values have it.
fn read(served: &Served, id: u32) -> ValueOwned {
    let table = served.0.table();
    let mut bytes = vec![];
    table.read(id, &mut bytes).unwrap();
    let ty = type_of(table, id);
    ValueOwned::des_shrink_wrap_dyn(&bytes, ty, &table.bundle).unwrap()
}

/// Writes the field's number `raw` to setting `id`, as a client's value of its type.
fn write(served: &mut Served, id: u32, raw: i64) -> Result<(), PropertyRefusal> {
    let table = served.0.table_mut();
    let ty = type_of(table, id).clone();
    let value = kinds::value_of(&ty, &table.bundle, raw).unwrap();
    let bytes = value.ser_shrink_wrap_dyn(&ty, &table.bundle).unwrap();
    table.write(id, &bytes)
}

#[test]
fn the_model_has_a_property_per_field_named_without_its_unit() {
    let mut v = values();
    let served = served(&mut v, fields()).unwrap();
    let model = served.0.bundle();
    let names: Vec<_> = model.root.items.iter().map(|i| i.ident.as_str()).collect();
    assert_eq!(
        names,
        ["braking", "side", "speed", "gain", "period"],
        "the fields' names, a quantity's without its unit"
    );
    assert_eq!(
        model.root.trait_name, "test_solver_2",
        "named after the solver"
    );
    assert_eq!(
        model.ext_crates.first().map(|c| c.crate_id.as_str()),
        Some("test_solver_2"),
        "the model's crate is named after the solver"
    );
    let docs = |i: usize| {
        model
            .root
            .items
            .get(i)
            .expect("the model has the property")
            .docs
            .join("\n")
    };
    assert_eq!(docs(2), "What speed_um_per_s does.", "the field's doc");
    // a count's type has no bounds: its doc names them
    assert_eq!(
        docs(3),
        "What gain does.\n\nFrom 0 to 200.",
        "a count's doc names its range"
    );
}

#[test]
fn reads_give_the_values_of_the_struct() {
    let mut v = values();
    let served = served(&mut v, fields()).unwrap();
    assert_eq!(read(&served, 0), ValueOwned::Bool(true), "the bool");
    assert!(
        matches!(read(&served, 1), ValueOwned::Enum { variant, .. } if variant == "more_open"),
        "the CHOICE's index 2 is its third name"
    );
    let table = served.0.table();
    let raw = |id: u32| kinds::number_of(&read(&served, id), type_of(table, id), &table.bundle);
    assert_eq!(raw(2), Some(700_000), "the speed in µm/s");
    assert_eq!(raw(3), Some(70), "the count");
    assert_eq!(raw(4), Some(1_000), "the period in µs");
}

#[test]
fn writes_go_to_the_struct_within_the_bounds() {
    let mut v = values();
    let mut served = served(&mut v, fields()).unwrap();
    write(&mut served, 0, 0).unwrap();
    write(&mut served, 1, 0).unwrap();
    write(&mut served, 2, 1_250_000).unwrap();
    write(&mut served, 3, 0).unwrap();
    // a count's type holds more than its range; the bytes of a quantity out of its range
    assert!(
        matches!(
            write(&mut served, 3, 201),
            Err(PropertyRefusal::Undecodable)
        ),
        "a count past its max"
    );
    let table = served.0.table_mut();
    let above = 2_000_001_i32.to_le_bytes();
    assert!(
        matches!(table.write(2, &above), Err(PropertyRefusal::Undecodable)),
        "a speed past its max"
    );
    assert!(
        matches!(table.write(9, &above), Err(PropertyRefusal::Unimplemented)),
        "no setting 9"
    );
    drop(served);
    assert!(!v.braking, "the bool written");
    assert_eq!(v.side, 0, "the CHOICE written");
    assert_eq!(v.speed_um_per_s, 1_250_000, "the speed written");
    assert_eq!(v.gain, 0, "the count written");
    assert_eq!(v.period_us, 1_000, "the period, not written, as it was");
}

#[test]
fn a_broken_table_is_refused_naming_the_setting() {
    let broken = |change: &dyn Fn(&mut Vec<Field>)| {
        let mut f = fields();
        change(&mut f);
        let mut v = values();
        served(&mut v, f).err().map(|e| e.to_string())
    };
    let cases: [(Change<'_>, &str); 9] = [
        (
            &|f| at(f, 0).name = "2fast".to_owned(),
            "`2fast` is not an identifier",
        ),
        (
            &|f| at(f, 3).name = "speed".to_owned(),
            "`speed` is declared twice",
        ),
        (&|f| at(f, 0).kind = 10, "`braking` has kind 10"),
        (&|f| at(f, 4).offset = 14, "`period_us` lies outside"),
        (&|f| at(f, 3).min = 300, "`gain` has its min above its max"),
        (&|f| at(f, 3).max = 50, "`gain` starts at 70"),
        (&|f| at(f, 1).choices.truncate(2), "`side` starts at 2"),
        (
            &|f| {
                if let Some(c) = at(f, 1).choices.first_mut() {
                    "more_open".clone_into(c);
                }
            },
            "`side`: a CHOICE takes",
        ),
        (
            &|f| at(f, 2).choices = vec!["x".to_owned()],
            "`speed_um_per_s`: a CHOICE takes",
        ),
    ];
    for (change, expected) in cases {
        let error = broken(change).unwrap_or_else(|| panic!("no error, expected {expected}"));
        assert!(error.contains(expected), "{error}, expected {expected}");
    }
}
