//! The generated client of `mm_api::Micromouse`.

use wire_weaver_client::{ClientConfig, Commander, WwClient};

/// A connection to one solver.
pub(crate) struct Client {
    pub(crate) cmd: Commander,
}

impl WwClient for Client {
    fn default_config() -> ClientConfig {
        ClientConfig::default()
    }

    fn try_from_cmd(cmd: Commander) -> Result<Self, wire_weaver_client::Error> {
        Ok(Self { cmd })
    }
}

mod api_client {
    wire_weaver::ww_codegen!(
        mm_api :: Micromouse for super::Client,
        client = "std_client"
    );
}
