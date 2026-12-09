//! The kernel body the translator reads into, and its errors.

use solidcore_ops as ops;

/// A solid body.
pub struct Body(pub(crate) ops::Body);

/// What went wrong, in the user's words.
#[derive(Clone, Debug, PartialEq)]
pub struct SolidError(pub String);

impl std::fmt::Display for SolidError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for SolidError {}

impl From<ops::Error> for SolidError {
    fn from(e: ops::Error) -> Self {
        SolidError(match e {
            ops::Error::Argument => "the solid modeler refused the input (a number out of range or a selection it can't use)".into(),
            ops::Error::Empty => "the operation left no solid".into(),
            ops::Error::NotSolid => "the operation did not give a closed solid".into(),
            other => format!("the solid modeler failed ({other})"),
        })
    }
}

pub type Result<T> = std::result::Result<T, SolidError>;

/// Two pieces of one ACIS body as one body.
pub(crate) fn join(a: &Body, b: &Body) -> Result<Body> {
    let u = ops::boolean::union_all(vec![a.0.copy()?, b.0.copy()?])?;
    Ok(Body(u))
}
