use super::*;
use zbus::Message;

const OWNER: &str = ":1.4";
const TARGET: &str = "/org/bluez/hci0/dev_12_34_56_78_9A_BC";

fn request() -> Message {
    Message::method_call("/org/carrot/BluetoothAgent", "RequestPasskey")
        .unwrap()
        .sender(OWNER)
        .unwrap()
        .interface("org.bluez.Agent1")
        .unwrap()
        .build(&())
        .unwrap()
}

#[tokio::test]
async fn prompt_checks_the_target_and_only_consumes_a_valid_answer_once() {
    let agent = Agent::new(OWNER, TARGET);
    let call = request();
    let other = ObjectPath::try_from("/org/bluez/hci1/other").unwrap();
    assert!(matches!(
        agent.request_passkey(call.header(), other).await,
        Err(Error::Rejected)
    ));
    assert!(agent.prompt().await.is_none());
    let device = ObjectPath::try_from(TARGET).unwrap();
    let (result, ()) = tokio::join!(biased;
        agent.request_passkey(call.header(), device.clone()),
        async {
            let id = agent.prompt().await.unwrap().id;
            for value in ["", "-12", "1234567", "1a2"] {
                assert!(matches!(agent.answer(&id, value).await, Err(Failure::Invalid)));
            }
            assert!(agent.display_passkey(call.header(), device.clone(), 2, 0).await.is_err());
            assert!(agent.answer(&id, "000042").await.is_ok());
            assert!(agent.answer(&id, "000042").await.is_err());
        }
    );
    assert_eq!(result.unwrap(), 42);
    assert!(agent.prompt().await.is_none());
}

#[tokio::test(start_paused = true)]
async fn pin_timeout_display_and_release_cannot_leave_a_live_prompt() {
    let agent = Agent::new(OWNER, TARGET);
    let call = request();
    let device = ObjectPath::try_from(TARGET).unwrap();
    assert!(matches!(
        agent.request_pin_code(call.header(), device.clone()).await,
        Err(Error::Canceled)
    ));
    assert!(agent.prompt().await.is_none());
    agent
        .display_passkey(call.header(), device.clone(), 123, 0)
        .await
        .unwrap();
    let display = agent.prompt().await.unwrap();
    assert_eq!(display.value, "000123");
    assert!(agent.answer(&display.id, "yes").await.is_err());
    agent.cancel(call.header()).await.unwrap();
    assert!(agent.prompt().await.is_none());
    let (result, ()) = tokio::join!(biased;
        agent.request_pin_code(call.header(), device),
        async {
            let id = agent.prompt().await.unwrap().id;
            assert!(agent.answer(&id, "12345678901234567").await.is_err());
            agent.release(call.header()).await.unwrap();
            assert!(agent.answer(&id, "1234").await.is_err());
        }
    );
    assert!(matches!(result, Err(Error::Canceled)));
    assert!(agent.prompt().await.is_none());
}
