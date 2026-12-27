//! No lamp.
pub enum Note {
    Key(#[expect(dead_code)] omnis_core::light::Key),
}
pub fn tell(_note: Note) -> bool {
    true
}
pub fn peer_linked(_up: bool) {}
