/*
 * goal_vm.c -- composable GoalVM reward evaluator.
 * Nexus pushes a flat NexusGoalDesc at runtime (zero-recompile curriculum);
 * each tick every term produces a normalised progress in [0,1]; reward is
 * sum(weight * delta_progress) plus a one-off completion bonus per term.
 */
#include "../internal.h"

static float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

static float dist_to(const NwEntity *e, const float xyz[3])
{
    float dx = e->pos[0] - xyz[0], dy = e->pos[1] - xyz[1], dz = e->pos[2] - xyz[2];
    return sqrtf(dx*dx + dy*dy + dz*dz);
}

static void term_eval(NexusWorld *w, const NexusGoalTerm *t,
                      float *progress, uint32_t *satisfied)
{
    float p = 0.0f;
    uint32_t sat = 0;
    const NwEntity *target = NULL;
    if (t->target_entity != 0) {
        int32_t idx = nw_entity_index_by_id(w, t->target_entity);
        if (idx >= 0) target = &w->entities[idx];
    }
    switch ((NwGoalOp)t->op) {
    case NW_GOAL_REACH_POS: {
        const NwEntity *e = target ? target : &w->entities[0];
        float d = dist_to(e, t->target_xyz);
        float radius = t->threshold > 0.0f ? t->threshold : 1.0f;
        p = clamp01(1.0f - d / 15.0f);
        sat = d <= radius;
        break;
    }
    case NW_GOAL_STACK_HEIGHT: {
        float h;
        if (target) {
            h = target->pos[1] + target->half[1];
        } else {
            uint32_t i;
            h = 0.0f;
            for (i = 1; i < w->entity_count; i++) {
                float top = w->entities[i].pos[1] + w->entities[i].half[1];
                if (top > h) h = top;
            }
        }
        float thr = t->threshold > 0.0f ? t->threshold : 1.0f;
        p = clamp01(h / thr);
        sat = h >= thr;
        break;
    }
    case NW_GOAL_BUILD_ENCLOSURE: {
        float thr = t->threshold > 0.0f ? t->threshold : 0.8f;
        p = clamp01(w->enclosure_score);
        sat = w->enclosure_score >= thr;
        break;
    }
    case NW_GOAL_SPAN_GAP: {
        float best = 0.0f;
        uint32_t i;
        float thr = t->threshold > 0.0f ? t->threshold : 2.0f;
        for (i = 1; i < w->entity_count; i++) {
            const NwEntity *e = &w->entities[i];
            float width = 2.0f * (e->half[0] > e->half[2] ? e->half[0] : e->half[2]);
            if ((e->flags & NW_FLAG_WELDED) && width > best) best = width;
        }
        p = clamp01(best / thr);
        sat = best >= thr;
        break;
    }
    case NW_GOAL_CARRY_TO_ZONE: {
        const NwEntity *e = target;
        float d;
        float radius = t->threshold > 0.0f ? t->threshold : 1.5f;
        if (!e && w->has_held) {
            int32_t idx = nw_entity_index_by_id(w, w->held_id);
            if (idx >= 0) e = &w->entities[idx];
        }
        if (!e) { p = 0.0f; sat = 0; break; }
        d = dist_to(e, t->target_xyz);
        p = clamp01(1.0f - d / 15.0f);
        sat = d <= radius;
        break;
    }
    case NW_GOAL_KEEP_STRESS_BELOW: {
        float thr = t->threshold > 0.0f ? t->threshold : 1.0f;
        p = clamp01(1.0f - w->peak_stress_ratio / thr);
        sat = w->peak_stress_ratio <= thr;
        break;
    }
    case NW_GOAL_ACTIVATE_SIGNAL: {
        float on = (w->signal_current > 0.0f || w->signal_sticky > 0.0f) ? 1.0f : 0.0f;
        p = on;
        sat = on > 0.5f;
        break;
    }
    case NW_GOAL_SURVIVE_TICKS: {
        float thr = t->threshold > 0.0f ? t->threshold : 1.0f;
        p = clamp01((float)w->tick / thr);
        sat = (float)w->tick >= thr;
        break;
    }
    case NW_GOAL_INVENTORY_COUNT: { /* v3.0 */
        float tot = 0.0f;
        uint32_t mi;
        float thr = t->threshold > 0.0f ? t->threshold : 1.0f;
        for (mi = 1; mi <= NW_MAT_SNOW; mi++) tot += (float)w->inventory[mi];
        p = clamp01(tot / thr);
        sat = tot >= thr;
        break;
    }
    case NW_GOAL_CREATURE_NEAR: { /* v3.0 */
        float radius = t->threshold > 0.0f ? t->threshold : 2.0f;
        float best = 1e30f;
        uint32_t i;
        if (target && target->kind == NW_ENTITY_CREATURE) {
            best = dist_to(target, w->entities[0].pos);
        } else {
            for (i = 1; i < w->entity_count; i++) {
                if (w->entities[i].kind != NW_ENTITY_CREATURE) continue;
                float d = dist_to(&w->entities[i], w->entities[0].pos);
                if (d < best) best = d;
            }
        }
        if (best >= 1e29f) { p = 0.0f; sat = 0; break; }
        p = clamp01(1.0f - best / 15.0f);
        sat = best <= radius;
        break;
    }
    default:
        p = 0.0f; sat = 0;
        break;
    }
    *progress = p;
    *satisfied = sat;
}

void nw_goal_reset_baseline(NexusWorld *w)
{
    uint32_t i;
    for (i = 0; i < NW_MAX_GOAL_TERMS; i++) {
        float p = 0.0f; uint32_t s = 0;
        if (i < w->goal.term_count && w->entity_count) {
            term_eval(w, &w->goal.terms[i], &p, &s);
        }
        w->goal_progress[i] = p;
        w->goal_prev[i] = p;
        w->goal_satisfied[i] = 0; /* completion bonus still earnable once */
    }
    w->goal_done = 0;
}

float nw_goal_evaluate(NexusWorld *w, int accumulate_reward)
{
    float reward = 0.0f;
    uint32_t i;
    uint32_t all_sat = w->goal.term_count > 0 ? 1u : 0u;
    if (!w->entity_count) return 0.0f;
    for (i = 0; i < w->goal.term_count && i < NW_MAX_GOAL_TERMS; i++) {
        float p; uint32_t sat;
        term_eval(w, &w->goal.terms[i], &p, &sat);
        if (accumulate_reward) {
            float delta = p - w->goal_prev[i];
            reward += w->goal.terms[i].weight * delta * 10.0f;
            if (sat && !w->goal_satisfied[i])
                reward += w->goal.terms[i].weight * 1.0f;
        }
        w->goal_prev[i] = p;
        w->goal_progress[i] = p;
        w->goal_satisfied[i] = sat;
        if (!sat) all_sat = 0;
    }
    w->goal_done = all_sat;
    return reward;
}
