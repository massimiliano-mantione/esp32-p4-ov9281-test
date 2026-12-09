// secrets.rs (WiFi credentials, BLE pin) is not in git: fail early with a clear message.
fn main() {
    println!("cargo:rerun-if-changed=secrets.rs");
    if !std::path::Path::new("secrets.rs").exists() {
        panic!("c3-sw/secrets.rs is missing: copy c3-sw/secrets.rs.example to it and fill it in");
    }
}
