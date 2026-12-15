from sim.sweep import crosscheck


def test_impact_law_agrees_with_mujoco_contact_on_a_still_flat_paddle():
    """Direct-form MuJoCo contact calibrated to e_n 0.85 on the first bounce; five bounces from 0.30 m. At the sim's
    0.5 ms step MuJoCo's contact restitution drifts with impact speed; at 0.1 ms it resolves the ~3 ms contact."""
    r = crosscheck(e_n=0.85, h0=0.30, n_bounces=5, dt=0.0001)
    assert len(r["still"]["law_apex_m"]) == len(r["still"]["contact_apex_m"]) == 5
    assert r["still"]["max_rel_diff"] < 0.03
