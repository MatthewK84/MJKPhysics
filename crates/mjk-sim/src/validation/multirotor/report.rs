//! temporary
/// Temporary.
#[must_use]
pub fn markdown(study: &super::MultirotorStudy) -> String {
    super::rows(study)
        .iter()
        .map(|r| {
            format!(
                "{} | {} | {} | {} | {} | {}\n",
                r.topic, r.vehicle, r.check, r.result, r.limit, r.passed
            )
        })
        .collect()
}
