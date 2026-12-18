use gbp_agent::RobotAgent;
use gbp_comms::{ObservationUpdate, RobotBroadcast};
use gbp_core::GbpConfig;
use gbp_map::map::{EdgeId, Map, Node, NodeId, NodeType, Edge, EdgeGeometry, SpeedProfile, SafetyProfile};
use heapless::Vec;

struct NullComms;
impl gbp_comms::CommsInterface for NullComms {
    type Error = ();
    fn broadcast(&mut self, _: &RobotBroadcast) -> Result<(), ()> { Ok(()) }
    fn receive_broadcasts(&mut self) -> Vec<RobotBroadcast, 8> { Vec::new() }
}

fn one_edge_map_with_max_speed(max_speed: f32) -> Map {
    let mut m = Map::new("one");
    m.add_node(Node { id: NodeId(0), position: [0.0,0.0,0.0], node_type: NodeType::Waypoint }).unwrap();
    m.add_node(Node { id: NodeId(1), position: [10.0,0.0,0.0], node_type: NodeType::Waypoint }).unwrap();
    m.add_edge(Edge {
        id: EdgeId(0), start: NodeId(0), end: NodeId(1),
        geometry: EdgeGeometry::Line { start:[0.0,0.0,0.0], end:[10.0,0.0,0.0], length:10.0 },
        speed: SpeedProfile { max:max_speed, nominal:2.0, accel_limit:1.0, decel_limit:1.0 },
        safety: SafetyProfile { clearance: 0.3 },
    }).unwrap();
    m
}

#[test]
fn step_produces_nonzero_velocity_when_trajectory_set() {
    let map = one_edge_map_with_max_speed(2.5);
    let mut agent = RobotAgent::new(NullComms, &map, 0, &GbpConfig::default());
    let mut edges: Vec<(EdgeId, f32), 32> = Vec::new();
    edges.push((EdgeId(0), 10.0)).unwrap();
    agent.set_trajectory(edges, 0.0);

    let obs = ObservationUpdate { position_s: 0.0, velocity: 0.0, current_edge: EdgeId(0) };
    let output = agent.step(obs);
    assert!(output.velocity > 0.0, "velocity should be positive after step");
}

#[test]
fn live_init_variance_updates_existing_agent_beliefs() {
    let map = one_edge_map_with_max_speed(2.5);
    let mut agent = RobotAgent::new(NullComms, &map, 0, &GbpConfig::default());
    let mut config = GbpConfig::default();
    config.init_variance = 16.0;

    agent.update_config(&config);

    assert!(agent.belief_vars().iter().all(|variance| (variance - 16.0).abs() < 1e-5));
}

#[test]
fn live_max_speed_caps_velocity_when_edge_limit_is_higher() {
    let map = one_edge_map_with_max_speed(2.5);
    let initial = GbpConfig::default();
    let mut agent = RobotAgent::new(NullComms, &map, 0, &initial);
    let mut edges: Vec<(EdgeId, f32), 32> = Vec::new();
    edges.push((EdgeId(0), 10.0)).unwrap();
    agent.set_trajectory(edges, 0.0);

    let mut tuned = initial;
    tuned.max_accel = 100.0;
    tuned.max_jerk = 10_000.0;
    tuned.max_speed = 0.35;
    agent.update_config(&tuned);

    let obs = ObservationUpdate { position_s: 0.0, velocity: 0.0, current_edge: EdgeId(0) };
    let mut highest_velocity = 0.0f32;
    for _ in 0..100 {
        highest_velocity = highest_velocity.max(agent.step(obs).velocity);
    }

    assert!(highest_velocity > 0.2, "test did not exercise the speed cap");
    assert!(
        highest_velocity <= tuned.max_speed + 1e-5,
        "velocity {} exceeded hardware cap {}",
        highest_velocity,
        tuned.max_speed,
    );
}

#[test]
fn live_edge_speed_limit_caps_velocity_when_hardware_limit_is_higher() {
    let map = one_edge_map_with_max_speed(0.45);
    let initial = GbpConfig::default();
    let mut agent = RobotAgent::new(NullComms, &map, 0, &initial);
    let mut edges: Vec<(EdgeId, f32), 32> = Vec::new();
    edges.push((EdgeId(0), 10.0)).unwrap();
    agent.set_trajectory(edges, 0.0);

    let mut tuned = initial;
    tuned.max_accel = 100.0;
    tuned.max_jerk = 10_000.0;
    tuned.max_speed = 2.0;
    agent.update_config(&tuned);

    let obs = ObservationUpdate { position_s: 0.0, velocity: 0.0, current_edge: EdgeId(0) };
    let mut highest_velocity = 0.0f32;
    for _ in 0..100 {
        highest_velocity = highest_velocity.max(agent.step(obs).velocity);
    }

    assert!(highest_velocity > 0.2, "test did not exercise the speed cap");
    assert!(
        highest_velocity <= 0.45 + 1e-5,
        "velocity {} exceeded edge cap",
        highest_velocity,
    );
}
