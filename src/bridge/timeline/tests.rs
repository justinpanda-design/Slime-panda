use super::*;

fn example(feet: bool) -> Vec<u8> {
    let mut data = Vec::new();
    fixture::write(&mut data, feet).unwrap();
    data
}

#[test]
fn scheduled_anchor_loss_reset_and_recovery() -> Result<()> {
    for feet in [false, true] {
        let data = example(feet);
        let summary = run(&data[..], |f| {
            match f.us {
                600_000 | 2_500_000 => {
                    assert!(f.anchored);
                    assert_eq!(f.hand_ik, [true, true]);
                    let pelvis = V::from_array(f.joints["pelvis"]);
                    assert!(pelvis.distance(V::Y * 0.96) < 1e-5);
                }
                700_000 => assert_eq!(f.hand_ik, [false, true]),
                800_000 => assert!((f.knee_deg[0] - 90.).abs() < 1.),
                810_000 => assert_eq!(f.input_issues["right_shin"], "sensor_error"),
                1_000_000 => assert_eq!(f.hand_ik, [true, false]),
                1_050_000 => assert_eq!(f.input_issues["left_shin"], "stale"),
                1_320_000 => assert_eq!(f.input_issues["hip"], "stale"),
                1_640_000 | 1_700_000 | 2_850_000 => assert!(!f.anchored),
                1_710_000 => assert!(f.anchored),
                1_800_000..=2_299_999 => assert!(f.joints.is_empty()),
                _ => {}
            }
            Ok(())
        })?;
        assert_eq!(summary.ticks, 1426);
        assert_eq!(summary.reset_events, 1);
        assert_eq!(summary.calibration_completions, 2);
        let first = if feet { 518_000 } else { 516_000 };
        assert_eq!(summary.calibrated_at_us, Some(first));
        assert_eq!(summary.last_calibrated_at_us, Some(first + 1_800_000));
        assert_eq!(
            summary.positions,
            if feet { [140, 132, 135] } else { [140, 0, 0] }
        );
        assert_eq!(
            summary.invalidations,
            if feet { [4, 5, 5] } else { [4, 0, 0] }
        );
        assert_eq!(summary.registrations, if feet { [1; 3] } else { [1, 0, 0] });
        assert!(summary.positions[0] > 0 && summary.invalidations[0] > 0);
        assert_eq!(summary.disconnects, summary.registrations);
        assert_eq!(
            summary,
            run(std::io::BufReader::with_capacity(5, &data[..]), |_| Ok(()))?
        );
    }
    Ok(())
}

#[test]
fn rejects_invalid_settings_times_and_truncation() {
    let data = String::from_utf8(example(false)).unwrap();
    for bad in [
        data.replace(ALGORITHM, "future"),
        data.replace("\"tick_us\":2000", "\"tick_us\":0"),
        data.replace("\"thigh\":0.44", "\"thigh\":-1"),
        data.replacen("\"observed_us\":0", "\"observed_us\":1", 1),
        data.replace("\"us\":2850000", "\"us\":1"),
        data.replace("END 0\n", ""),
        format!("{data}extra\n"),
    ] {
        assert_ne!(bad, data);
        assert!(run(bad.as_bytes(), |_| Ok(())).is_err());
    }
}
