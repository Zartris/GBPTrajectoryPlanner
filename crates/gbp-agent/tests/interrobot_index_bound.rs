use gbp_agent::interrobot_set::InterRobotFactorSet;
use gbp_core::dynamics_factor::DynamicsFactor;
use gbp_core::factor_node::FactorKind;
use gbp_core::interrobot_factor::InterRobotFactor;
use gbp_core::FactorGraph;
use std::vec::Vec;

type Graph = FactorGraph<4, 8>;
type Entry = (u32, usize, usize, f32);

const LABELS: [(u32, usize, f32); 4] = [
    (10, 1, 201.0),
    (10, 2, 202.0),
    (20, 1, 203.0),
    (30, 1, 204.0),
];

const ORDERS: [[usize; 4]; 24] = [
    [0, 1, 2, 3],
    [0, 1, 3, 2],
    [0, 2, 1, 3],
    [0, 2, 3, 1],
    [0, 3, 1, 2],
    [0, 3, 2, 1],
    [1, 0, 2, 3],
    [1, 0, 3, 2],
    [1, 2, 0, 3],
    [1, 2, 3, 0],
    [1, 3, 0, 2],
    [1, 3, 2, 0],
    [2, 0, 1, 3],
    [2, 0, 3, 1],
    [2, 1, 0, 3],
    [2, 1, 3, 0],
    [2, 3, 0, 1],
    [2, 3, 1, 0],
    [3, 0, 1, 2],
    [3, 0, 2, 1],
    [3, 1, 0, 2],
    [3, 1, 2, 0],
    [3, 2, 0, 1],
    [3, 2, 1, 0],
];

fn token(graph: &Graph, idx: usize) -> f32 {
    match graph.get_factor_kind(idx).expect("model index must exist") {
        FactorKind::Dynamics(factor) => factor.v_nom,
        FactorKind::InterRobot(factor) => factor.dist,
        FactorKind::VelocityBound(_) => panic!("checker never creates velocity bounds"),
    }
}

fn insert_label(
    label: usize,
    graph: &mut Graph,
    set: &mut InterRobotFactorSet,
    model_graph: &mut Vec<f32>,
    model_entries: &mut Vec<Entry>,
) {
    let (robot, k, marker) = LABELS[label];
    if model_entries
        .iter()
        .any(|(rid, var_k, _, _)| *rid == robot && *var_k == k)
    {
        return;
    }

    let mut factor = InterRobotFactor::new(k, 1.0, 1.0, 1.0);
    factor.dist = marker;
    let idx = graph
        .add_factor(FactorKind::InterRobot(factor))
        .expect("checker graph capacity");
    assert!(set.insert(robot, k, idx));
    assert_eq!(idx, model_graph.len());
    model_graph.push(marker);
    model_entries.push((robot, k, idx, marker));
}

fn model_remove_at(position: usize, model_graph: &mut Vec<f32>, model_entries: &mut Vec<Entry>) {
    let (_, _, factor_idx, _) = model_entries.swap_remove(position);
    let last_idx = model_graph.len() - 1;
    model_graph.swap_remove(factor_idx);
    if factor_idx != last_idx {
        let moved = model_entries
            .iter_mut()
            .find(|(_, _, stored_idx, _)| *stored_idx == last_idx)
            .expect("exactly one model entry must name the swapped factor");
        moved.2 = factor_idx;
    }
}

fn apply_action(
    action: u8,
    graph: &mut Graph,
    set: &mut InterRobotFactorSet,
    model_graph: &mut Vec<f32>,
    model_entries: &mut Vec<Entry>,
) {
    match action {
        0..=3 => {
            let (robot, k, _) = LABELS[action as usize];
            set.remove_single(robot, k, graph);
            if let Some(pos) = model_entries
                .iter()
                .position(|(rid, var_k, _, _)| *rid == robot && *var_k == k)
            {
                model_remove_at(pos, model_graph, model_entries);
            }
        }
        4..=6 => {
            let robot = [10, 20, 30][action as usize - 4];
            set.remove_robot(robot, graph);
            while let Some(pos) = model_entries
                .iter()
                .position(|(rid, _, _, _)| *rid == robot)
            {
                model_remove_at(pos, model_graph, model_entries);
            }
        }
        7 => {
            set.remove_all(graph);
            model_graph.truncate(2);
            model_entries.clear();
        }
        8..=11 => {
            insert_label(action as usize - 8, graph, set, model_graph, model_entries);
        }
        12 => {}
        _ => unreachable!(),
    }
}

fn assert_invariant(
    graph: &Graph,
    set: &InterRobotFactorSet,
    model_graph: &[f32],
    model_entries: &[Entry],
    trace: &str,
) {
    assert_eq!(
        graph.factor_count(),
        model_graph.len(),
        "factor count: {trace}"
    );
    assert_eq!(set.count(), model_entries.len(), "entry count: {trace}");

    for (idx, expected) in model_graph.iter().enumerate() {
        assert_eq!(
            token(graph, idx),
            *expected,
            "factor {idx} identity: {trace}"
        );
    }

    let mut actual = Vec::new();
    for &(robot, k, idx) in set.iter() {
        assert!(
            idx < graph.factor_count(),
            "stored index {idx} is out of range for {} factors: {trace}",
            graph.factor_count(),
        );
        actual.push((robot, k, idx, token(graph, idx)));
    }
    assert_eq!(actual, model_entries, "stored index mapping: {trace}");
}

fn check_case(order: [usize; 4], word: [u8; 4]) {
    let mut graph = Graph::new(0.0, 1.0, 0.5);
    let mut set = InterRobotFactorSet::new();
    let mut model_graph = vec![101.0, 102.0];
    let mut model_entries = Vec::new();

    for (idx, marker) in model_graph.iter().enumerate() {
        graph
            .add_factor(FactorKind::Dynamics(DynamicsFactor::new(
                [idx, idx + 1],
                0.1,
                0.1,
                *marker,
            )))
            .expect("checker graph capacity");
    }
    for &label in order.iter() {
        insert_label(
            label,
            &mut graph,
            &mut set,
            &mut model_graph,
            &mut model_entries,
        );
    }

    let trace = format!("insert={order:?}, actions={word:?}");
    assert_invariant(&graph, &set, &model_graph, &model_entries, &trace);
    for (step, action) in word.iter().enumerate() {
        apply_action(
            *action,
            &mut graph,
            &mut set,
            &mut model_graph,
            &mut model_entries,
        );
        assert_invariant(
            &graph,
            &set,
            &model_graph,
            &model_entries,
            &format!("{trace}, step={step}, action={action}"),
        );
    }
}

#[test]
fn swap_remove_index_invariant_holds_for_all_bounded_lifecycles() {
    for order in ORDERS {
        for encoded in 0usize..13usize.pow(4) {
            let mut n = encoded;
            let mut word = [0u8; 4];
            for digit in &mut word {
                *digit = (n % 13) as u8;
                n /= 13;
            }
            check_case(order, word);
        }
    }
}
