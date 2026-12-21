//! Shared overlap cases: the viewer's findOverlaps (viewer/viewer.js) is
//! checked against the same file by viewer/test/detailed.test.js.

use serde::Deserialize;
use traffic_view_api::{find_overlaps, AgentView, FrameView};

#[derive(Deserialize)]
struct Case {
    name: String,
    agents: Vec<AgentView>,
    expect: Vec<(u64, u64)>,
}

#[derive(Deserialize)]
struct Cases {
    cases: Vec<Case>,
}

#[test]
fn shared_overlap_cases() {
    let text = include_str!("../testdata/overlap_cases.json");
    let cases: Cases = serde_json::from_str(text).expect("valid cases file");
    assert!(cases.cases.len() >= 10);
    for c in cases.cases {
        let frame = FrameView {
            t: 0.0,
            agents: c.agents,
            ..FrameView::default()
        };
        assert_eq!(find_overlaps(&frame), c.expect, "case: {}", c.name);
    }
}
