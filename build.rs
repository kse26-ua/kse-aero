fn main() {
    println!("cargo:rerun-if-changed=src/icons/kse_aero.ico");

    #[cfg(target_os = "windows")]
    {
        let mut res = winresource::WindowsResource::new();
        res.set_icon("src/icons/kse_aero.ico");
        res.set("ProductName", "KSE Aero");
        res.set("FileDescription", "KSE Aero - 3D Aerodynamic Studio");
        res.set("CompanyName", "Andrii Tatarenkov");
        res.set("LegalCopyright", "Copyright (c) 2026 Andrii Tatarenkov");
        if let Err(err) = res.compile() {
            eprintln!("cargo:warning=failed to embed Windows icon resource: {err}");
            std::process::exit(1);
        }
    }
}
