use carrot_protocol::API_VERSION;
use carrot_web::http::ApiDoc;
use utoipa::OpenApi;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut doc = ApiDoc::openapi();
    doc.info.version = API_VERSION.into();
    doc.info.license = None;
    println!("{}", doc.to_pretty_json()?);
    Ok(())
}
