fn main() {
    embuild::espidf::sysenv::output();
    // Keep defmt's `.defmt.end` out of the loaded image (see defmt-end.x).
    let dir = std::env::var("CARGO_MANIFEST_DIR").unwrap();
    println!("cargo:rustc-link-arg=-T{dir}/defmt-end.x");
    println!("cargo:rerun-if-changed=defmt-end.x");
}
