use carrot_protocol::API_VERSION;
use carrot_web::http::ApiDoc;
use utoipa::OpenApi;
use utoipa::openapi::security::{ApiKey, ApiKeyValue, Http, HttpAuthScheme, SecurityScheme};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut doc = ApiDoc::openapi();
    doc.info.version = API_VERSION.into();
    doc.info.license = None;
    let components = doc.components.as_mut().expect("HTTP schemas");
    components.add_security_scheme(
        "bearer",
        SecurityScheme::Http(Http::new(HttpAuthScheme::Bearer)),
    );
    components.add_security_scheme(
        "csrf",
        SecurityScheme::ApiKey(ApiKey::Header(ApiKeyValue::new("X-Carrot-CSRF"))),
    );
    println!("{}", doc.to_pretty_json()?);
    Ok(())
}
