use crate::{
    dashcam::download_dispatch,
    http::{decode_request, Application, RequestBody, ResponseBody},
    http_response::{boxed_body, error_response, text},
    Error,
};
use hyper::{body::Incoming, header, Request, Response, StatusCode};
use std::{convert::Infallible, sync::Arc};

pub(crate) async fn route(
    mut request: Request<Incoming>,
    app: Arc<Application>,
    sound: crate::web_sound_http::Sessions,
) -> Result<Response<ResponseBody>, Infallible> {
    let context = crate::request_body::DecodeContext::default();
    request.extensions_mut().insert(context.clone());
    let head = request.method() == hyper::Method::HEAD;
    let mut request = decode_request(request);
    let prefetched =
        std::future::poll_fn(|cx| std::task::Poll::Ready(request.body_mut().prefetch(cx))).await;
    let mut response = match prefetched {
        Ok(()) => {
            if let Some(expectation) = request
                .extensions()
                .get::<hyper::ext::RawConditionalHeaders>()
                .and_then(|headers| headers.get(&header::EXPECT))
                .or_else(|| request.headers().get(header::EXPECT))
                .filter(|value| {
                    request.version() == hyper::Version::HTTP_11 && !value.as_bytes().is_empty()
                })
            {
                if expectation.as_bytes().eq_ignore_ascii_case(b"100-continue") {
                    match request
                        .extensions()
                        .get::<hyper::ext::ContinueSignal>()
                        .map(hyper::ext::ContinueSignal::send)
                        .transpose()
                    {
                        Ok(_) => dispatch(request, app, sound).await?,
                        Err(error) => error_response(error.to_string(), head).map(boxed_body),
                    }
                } else {
                    let expectation = String::from_utf8_lossy(expectation.as_bytes());
                    text(
                        StatusCode::EXPECTATION_FAILED,
                        &format!("Unknown Expect: {expectation}"),
                        head,
                    )
                    .map(boxed_body)
                }
            } else {
                dispatch(request, app, sound).await?
            }
        }
        Err(failure) => {
            let error = Error::Request(failure);
            crate::http_response::parser_response(&error, head)
                .unwrap_or_else(|| error_response(error.to_string(), head))
                .map(boxed_body)
        }
    };
    if context.requires_close() {
        response
            .extensions_mut()
            .insert(hyper::ext::CloseAfterResponse);
    }
    Ok(response)
}

async fn dispatch(
    request: Request<RequestBody>,
    app: Arc<Application>,
    sound: crate::web_sound_http::Sessions,
) -> Result<Response<ResponseBody>, Infallible> {
    if let Some(response) = download_dispatch(&request, &app.dashcam_metadata).await {
        return Ok(response);
    }
    crate::http_routes::dispatch(request, app, sound)
        .await
        .map(|response| response.map(boxed_body))
}
