import assert from 'node:assert/strict'
import test from 'node:test'
import { duration, rank, updateReadme } from './ranking.mjs'

const tasks = ['a', 'b']
const header =
  'model,harness,effort,task,aps,final_match,efficiency_score,placed,objects,elapsed_s,position_mm,rotation_deg,input_tokens,output_tokens'
const first = 'astra,Codex,high,a,90,98,82,1,1,30.25,1,6,100,'
const second = 'astra,Codex,high,b,70,80,60,1,4,29.5,5,20,200,'
const csv = [header, first, second].join('\n')

test('average by scene, sum actual time and distinguish missing usage from zero', () => {
  const [row] = rank(csv, tasks)
  assert.deepEqual([row.score, row.progress, row.position, row.rotation], [80, 62.5, 3, 13])
  assert.deepEqual([row.finalMatch, row.efficiencyScore], [89, 71])
  assert.deepEqual([row.seconds, row.input, row.output], [60, 300, null])
  assert.equal(rank(csv.replace('100,', '100,0'), tasks)[0].output, 0)
})

test('rank separate harnesses and efforts before rounding', () => {
  const another = [first, second].map((line) => line.replace('Codex', 'OpenCode').replace('90,98,', '90.001,98.002,'))
  const otherEffort = [first, second].map((line) => line.replace('high', 'low').replace('70,80,', '60,60,'))
  const rows = rank([csv, ...another, ...otherEffort].join('\n'), tasks)
  assert.deepEqual(
    rows.map((r) => [r.harness, r.effort]),
    [
      ['OpenCode', 'high'],
      ['Codex', 'high'],
      ['Codex', 'low'],
    ],
  )
})

test('incomplete, duplicated and malformed results cannot replace the leaderboard', () => {
  assert.throws(() => rank(header + '\n' + first, tasks), /Missing b/)
  assert.throws(() => rank(csv + '\n' + first, tasks), /Duplicate a/)
  assert.throws(() => rank(csv.replace('90,', ','), tasks), /Invalid aps/)
  assert.throws(() => rank(csv.replace('98,', '97,'), tasks), /Inconsistent APS/)
  assert.throws(() => rank(csv.replace('82,', ','), tasks), /Invalid efficiency_score/)
  assert.throws(() => rank(csv.replace('90,', '101,'), tasks), /Out-of-range/)
})

test('update only the marked table and leave a second build unchanged', () => {
  const rows = rank(csv, tasks)
  const source = 'top\n<!-- leaderboard:start -->\nold\n<!-- leaderboard:end -->\nend'
  const updated = updateReadme(source, rows)
  assert.match(updated, /^top\n<!-- leaderboard:start -->/)
  assert.ok(updated.includes('**astra**&nbsp;<sub>(high)</sub><br><sub>+ Codex</sub>'))
  assert.ok(!updateReadme(source, [{ ...rows[0], effort: '' }]).includes('()'))
  assert.ok(updated.includes('Final<br>Match | Efficiency<br>Score'))
  assert.match(updated, /89.00 \| 71.00 \| 62.50% \| 0:01:00/)
  assert.match(updated, /<!-- leaderboard:end -->\nend$/)
  assert.equal(updateReadme(updated, rows), updated)
  assert.throws(() => updateReadme(source + source, rows), /one marked/)
})

test('total time rounds once after summing and displays hours', () => {
  const [row] = rank(csv.replace('30.25', '1800.4').replace('29.5', '1799.4'), tasks)
  assert.equal(duration(row.seconds), '1:00:00')
  assert.equal(duration(2703), '0:45:03')
  assert.equal(duration(7200), '2:00:00')
})
