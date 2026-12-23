// Pure geometry and report calculations for simulated paths (metres, seconds).
const RunAnalysis = (() => {
  // Distance from the simulated rover centre to an axis-aligned solid.
  function nearest(x, y, boxes) {
    let best = Infinity
    for (const r of boxes) {
      const dx = Math.max(0, r.x - x, x - r.x - r.b)
      const dy = Math.max(0, r.y - y, y - r.y - r.d)
      best = Math.min(best, dx*dx + dy*dy)
    }
    return Math.sqrt(best)
  }

  function summarize(sample, boxes, a, b) {
    if (!(Number.isFinite(a) && Number.isFinite(b) && b > a && a >= 0)) {
      throw new RangeError('Select a positive time interval')
    }
    const count = Math.min(12000, Math.ceil((b-a)*10))
    const step = (b-a)/count
    const times = [], distances = []
    let min = Infinity, closest = a, peak = 0, stationary = 0
    for (let i=0; i<=count; i++) {
      const t = i===count ? b : a + step*i
      const p = sample(t)
      const d = nearest(p.x,p.y,boxes)
      if (d < min) { min = d; closest = t }
      if (i<count && Math.abs(p.v)<.001) stationary += step
      peak = Math.max(peak,Math.abs(p.v))
      times.push(t)
      distances.push(d)
    }
    return {start_s:a,end_s:b,step_s:step,travel_m:sample(b).d-sample(a).d,
      peak_m_s:peak,stationary_s:stationary,nearest_centre_m:min,closest_s:closest,
      times, distances}
  }
  return {nearest, summarize}
})()
if (typeof module !== 'undefined') module.exports = RunAnalysis
