// src/bins/simulator/src/ws_server.rs
use axum::extract::ws::{Message, WebSocket};
use axum::{
    extract::{State, WebSocketUpgrade},
    response::{IntoResponse, Response},
    routing::get,
    Json, Router,
};
use gbp_core::GbpConfig;
use gbp_map::map::{Map, NodeType};
use std::sync::Arc;
use tokio::sync::{broadcast, mpsc, watch};
use tracing::{info, warn};

pub type WsTx = broadcast::Sender<String>;

#[derive(Clone, Debug, serde::Serialize)]
pub struct ViewerStatus {
    pub scenario: String,
    pub map_id: String,
    pub robot_count: usize,
    pub d_safe: f32,
    pub websocket_path: &'static str,
}

#[derive(Clone, Debug, serde::Serialize)]
pub struct ViewerNode {
    pub id: u16,
    pub position: [f32; 3],
    pub kind: String,
}

#[derive(Clone, Debug, serde::Serialize)]
pub struct ViewerEdge {
    pub id: u16,
    pub start: u16,
    pub end: u16,
    pub length: f32,
    pub points: Vec<[f32; 3]>,
}

#[derive(Clone, Debug, serde::Serialize)]
pub struct ViewerMap {
    pub map_id: String,
    pub nodes: Vec<ViewerNode>,
    pub edges: Vec<ViewerEdge>,
}

#[derive(Clone, Debug)]
pub struct ViewerData {
    pub status: ViewerStatus,
    pub map: ViewerMap,
}

#[derive(Clone)]
struct AppState {
    tx: WsTx,
    cmd_tx: mpsc::Sender<String>,
    viewer: Arc<ViewerData>,
    config: watch::Receiver<GbpConfig>,
}

/// Build the axum router. Separated from bind so it can be tested.
pub fn build_router(
    tx: WsTx,
    cmd_tx: mpsc::Sender<String>,
    viewer: Arc<ViewerData>,
    config: watch::Receiver<GbpConfig>,
) -> Router {
    let state = AppState { tx, cmd_tx, viewer, config };
    Router::new()
        .route("/ws", get(ws_handler))
        .route("/api/status", get(status_handler))
        .route("/api/map", get(map_handler))
        .route("/api/config", get(config_handler))
        .route("/api/config/defaults", get(default_config_handler))
        .with_state(state)
}

pub fn build_viewer_data(
    map: &Map,
    scenario: impl Into<String>,
    robot_count: usize,
    d_safe: f32,
) -> ViewerData {
    let map_id = map.map_id.to_string();
    let nodes = map
        .nodes
        .iter()
        .map(|node| ViewerNode {
            id: node.id.0,
            position: map_to_world(node.position),
            kind: node_kind(node.node_type).into(),
        })
        .collect();
    let edges = map
        .edges
        .iter()
        .map(|edge| {
            let length = edge.geometry.length();
            let segments = 48;
            let points = (0..=segments)
                .map(|index| {
                    let s = length * index as f32 / segments as f32;
                    map_to_world(map.eval_position(edge.id, s).unwrap_or([0.0; 3]))
                })
                .collect();
            ViewerEdge {
                id: edge.id.0,
                start: edge.start.0,
                end: edge.end.0,
                length,
                points,
            }
        })
        .collect();
    ViewerData {
        status: ViewerStatus {
            scenario: scenario.into(),
            map_id: map_id.clone(),
            robot_count,
            d_safe,
            websocket_path: "/ws",
        },
        map: ViewerMap {
            map_id,
            nodes,
            edges,
        },
    }
}

fn map_to_world([x, y, z]: [f32; 3]) -> [f32; 3] {
    [x, z, -y]
}

fn node_kind(kind: NodeType) -> &'static str {
    match kind {
        NodeType::Waypoint => "waypoint",
        NodeType::Merge => "merge",
        NodeType::Divert => "divert",
        NodeType::Charger => "charger",
        NodeType::Toploader => "toploader",
        NodeType::Discharge => "discharge",
    }
}

async fn status_handler(State(state): State<AppState>) -> impl IntoResponse {
    Json(state.viewer.status.clone())
}

async fn map_handler(State(state): State<AppState>) -> impl IntoResponse {
    Json(state.viewer.map.clone())
}

async fn config_handler(State(state): State<AppState>) -> impl IntoResponse {
    Json(*state.config.borrow())
}

async fn default_config_handler() -> impl IntoResponse {
    Json(GbpConfig::default())
}

async fn ws_handler(ws: WebSocketUpgrade, State(state): State<AppState>) -> Response {
    ws.on_upgrade(move |socket| handle_socket(socket, state.tx, state.cmd_tx))
}

async fn handle_socket(mut socket: WebSocket, tx: WsTx, cmd_tx: mpsc::Sender<String>) {
    let mut rx = tx.subscribe();
    info!("viewer connected");
    loop {
        tokio::select! {
            result = rx.recv() => {
                match result {
                    Ok(json) => {
                        if socket.send(Message::Text(json.into())).await.is_err() {
                            break;
                        }
                    }
                    Err(broadcast::error::RecvError::Lagged(n)) => {
                        warn!("ws lagged {} frames", n);
                    }
                    Err(broadcast::error::RecvError::Closed) => break,
                }
            }
            msg = socket.recv() => {
                match msg {
                    Some(Ok(Message::Text(cmd))) => {
                        let _ = cmd_tx.send(cmd).await;
                    }
                    Some(Ok(Message::Close(_))) | None => break,
                    Some(Err(_)) => break,
                    _ => {}
                }
            }
        }
    }
    info!("viewer disconnected");
}

#[cfg(test)]
mod tests {
    use super::*;
    use gbp_map::map::Map;
    use tokio::sync::{broadcast, mpsc};

    #[tokio::test]
    async fn ws_router_builds_without_panic() {
        let (tx, _rx) = broadcast::channel::<String>(16);
        let (cmd_tx, _cmd_rx) = mpsc::channel::<String>(8);
        let viewer = Arc::new(build_viewer_data(&Map::new("test"), "test", 0, 1.3));
        let (_config_tx, config_rx) = watch::channel(GbpConfig::default());
        let _router = build_router(tx, cmd_tx, viewer, config_rx);
    }

    #[test]
    fn viewer_coordinates_are_y_up() {
        assert_eq!(map_to_world([2.0, 3.0, 4.0]), [2.0, 4.0, -3.0]);
    }

    #[test]
    fn config_reader_tracks_live_updates() {
        let (config_tx, config_rx) = watch::channel(GbpConfig::default());
        let updated = GbpConfig {
            d_safe: 2.4,
            ..GbpConfig::default()
        };
        config_tx.send(updated).unwrap();
        assert_eq!(*config_rx.borrow(), updated);
    }
}
