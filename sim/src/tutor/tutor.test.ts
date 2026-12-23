import assert from "node:assert/strict";
import { describe, test } from "node:test";
import { KNOBS } from "../scenes.ts";
import { localTurn } from "../localChat.ts";
import { chatDisplayFromPartial, parseChatReply } from "./chatParse.ts";
import { gradeByNumber } from "./numberGrade.ts";

describe("chatParse", () => {
  test("extracts streaming partial text and preserves LaTeX backslashes", () => {
    const partial = '{"text":"Drag $\\\\theta$ up.\\nNext';
    assert.equal(chatDisplayFromPartial(partial), "Drag $\\theta$ up.\nNext");
    assert.equal(chatDisplayFromPartial('{"t": 1.2'), "");
  });

  test("parseChatReply validates required text field", () => {
    const parsed = parseChatReply('{"text":"  Look at $t=2$. ","t":2,"chart":null}');
    assert.equal(parsed.text, "Look at $t=2$.");
    assert.equal(parsed.t, 2);
    assert.equal(parsed.chart, null);
    assert.throws(() => parseChatReply('{"text":"   "}'));
  });
});

describe("numberGrade", () => {
  test("grades numeric seed questions accurately", () => {
    const qWeight = "What is the weight and how does T/W follow?";
    assert.equal(gradeByNumber(qWeight, "The weight is 19.6 N and T/W divides thrust by weight.")?.verdict, "right");
    assert.equal(gradeByNumber(qWeight, "19.6 N")?.verdict, "partial");
    assert.equal(gradeByNumber(qWeight, "The weight is 80 N.")?.verdict, "wrong");
    assert.equal(gradeByNumber("Unrelated qualitative question?", "yes"), null);

    const qRocket = "With mass ratio 4 and Isp 300 s, what are the final speed and accelerations?";
    assert.equal(gradeByNumber(qRocket, "Final speed is 4078 m/s, start 221 m/s^2, burnout 883 m/s^2.")?.verdict, "right");
    assert.equal(gradeByNumber(qRocket, "Final speed is 4078 m/s.")?.verdict, "partial");
  });
});

describe("localChat", () => {
  test("handles phase plot, clamped knobs, and time scrubbing offline", () => {
    const phase = localTurn("show the phase plane", 0, "state", KNOBS);
    assert.equal(phase.chart?.x, "height");
    assert.deepEqual(phase.chart?.y, ["rate"]);

    const clamped = localTurn("set step dt to 99", 0, "step", KNOBS);
    assert.equal(clamped.knob?.key, "dt");
    assert.equal(clamped.knob?.value, 0.5);

    const scrub = localTurn("jump to 3.5 seconds", 0, "mass", KNOBS);
    assert.equal(scrub.time, 3.5);
  });
});
