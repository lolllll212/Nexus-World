/*
 * blueprint_gate.c -- Netron-AGI pre-commit physics shield.
 *
 * Runs a proposed action plan on a private Dreaming Fork (the live Trunk
 * is never mutated), then checks four invariants on the outcome:
 *   static equilibrium (CoM inside support footprint),
 *   peak stress ratio <= 1 with no fracture during the plan,
 *   egress volume reachable from the agent,
 *   plan tool-energy within budget.
 * On failure the report carries a witness (deterministic state hash of
 * the fork outcome) plus the offending entity id -- the counterexample a
 * CEGIS / Z3 loop (python/netron_bridge.py) consumes to repair the plan.
 */
#include "../internal.h"

NwStatus nexus_world_verify_blueprint(const NexusWorld *w, const NexusAction *plan,
                                      uint32_t plan_len, NexusVerifyReport *out_report)
{
    NexusWorld *fork = NULL;
    NexusVerifyReport rep;
    NwStatus st;
    uint32_t i;
    float energy0;
    NexusWorld *mw;
    if (!w || !out_report) return NW_ERR_INVALID_ARG;
    memset(&rep, 0, sizeof(rep));
    mw = (NexusWorld *)w;
    if (plan_len > 0 && !plan) return NW_ERR_INVALID_ARG;
    for (i = 0; i < plan_len; i++) {
        if (!nw_action_finite(&plan[i])) {
            nw_set_error(mw, "blueprint plan contains NaN/Inf");
            rep.passed = 0;
            rep.violation_code = NW_VIOL_COM_UNSTABLE;
            rep.witness_state_hash = nw_hash_world(w);
            *out_report = rep;
            return NW_ERR_NAN_DETECTED;
        }
    }
    st = nexus_world_fork(w, &fork);
    if (st != NW_OK) return st;
    energy0 = fork->energy_used;
    for (i = 0; i < plan_len; i++) {
        NexusObs scratch;
        (void)nexus_world_step(fork, &plan[i], 1, NW_OBS_FLAG_OCC_ONLY, &scratch);
    }
    rep.witness_state_hash = nw_hash_world(fork);
    rep.peak_stress_ratio = fork->peak_stress_ratio;
    {
        float before_peak = mw->peak_stress_ratio;
        if (fork->peak_stress_ratio > before_peak) rep.peak_stress_ratio = fork->peak_stress_ratio;
        else rep.peak_stress_ratio = before_peak > rep.peak_stress_ratio ? before_peak : rep.peak_stress_ratio;
    }
    rep.min_com_margin = fork->min_com_margin;

    /* --- stress / fracture --- */
    if (fork->peak_stress_ratio > 1.0f) {
        rep.violation_code |= NW_VIOL_OVER_STRESS;
        rep.offending_entity_id = fork->nearest_defect_entity > 0
                                      ? (uint32_t)fork->nearest_defect_entity
                                      : fork->last_fracture_id;
    }
    if (fork->fractured_count > mw->fractured_count) {
        rep.violation_code |= NW_VIOL_OVER_STRESS;
        if (!rep.offending_entity_id) rep.offending_entity_id = fork->last_fracture_id;
    }
    /* --- static equilibrium: unsupported bodies off the ground --- */
    {
        uint32_t j;
        /* settle briefly so transient spawns land before judging CoM */
        for (j = 0; j < 30; j++) {
            NexusObs scratch;
            NexusAction idle;
            memset(&idle, 0, sizeof(idle));
            (void)nexus_world_step(fork, &idle, 1, NW_OBS_FLAG_OCC_ONLY, &scratch);
        }
        rep.witness_state_hash = nw_hash_world(fork);
        rep.peak_stress_ratio = fork->peak_stress_ratio > rep.peak_stress_ratio
                                    ? fork->peak_stress_ratio : rep.peak_stress_ratio;
        rep.min_com_margin = fork->min_com_margin;
        for (j = 1; j < fork->entity_count; j++) {
            const NwEntity *e = &fork->entities[j];
            float bottom = e->pos[1] - e->half[1];
            if (e->flags & NW_FLAG_HELD) continue;
            if (bottom > 0.6f && !e->supported && !(e->flags & NW_FLAG_SLEEPING)) {
                /* still falling after settle: treat as unstable only if the
                 * plan left it floating well above any support */
                rep.violation_code |= NW_VIOL_COM_UNSTABLE;
                if (!rep.offending_entity_id) rep.offending_entity_id = e->id;
                break;
            }
            if (bottom > 0.05f && e->supported) {
                /* supported but CoM outside the support footprint */
                float m = nw_compute_min_com_margin(fork, e, NULL);
                if (m < -0.05f) {
                    rep.violation_code |= NW_VIOL_COM_UNSTABLE;
                    if (!rep.offending_entity_id) rep.offending_entity_id = e->id;
                    break;
                }
            }
        }
    }
    /* --- egress --- */
    {
        int32_t reach = 0;
        uint32_t cells = nw_egress_reachable(fork, &reach);
        if (cells < 8 || reach < 3) {
            rep.violation_code |= NW_VIOL_EGRESS_BLOCKED;
            if (!rep.offending_entity_id) rep.offending_entity_id = 0;
        }
    }
    /* --- energy --- */
    if (fork->energy_used - energy0 > NW_VERIFY_ENERGY_BUDGET) {
        rep.violation_code |= NW_VIOL_ENERGY_OVER;
    }
    rep.passed = rep.violation_code == 0 ? 1u : 0u;
    *out_report = rep;
    nexus_world_destroy(fork);
    if (!rep.passed) {
        nw_set_error(mw, "blueprint verification failed (see report)");
        return NW_OK; /* check ran; failure detail lives in the report */
    }
    return NW_OK;
}
