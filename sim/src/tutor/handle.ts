import { chatDisplayFromPartial, parseChatReply } from "./chatParse";
import { grokStreamDeltas, grokText, missingKey, readJson } from "./grok";
import { levelById } from "./levels";
import { renderLessonContext } from "../lessonContext";
import { formatRplContext, RPL_GRAPH } from "../lab/rplGraph";
import { gradeByNumber } from "./numberGrade";
import { buildChatInstructions, buildChatUserMessage, GRADE_INSTRUCTIONS, QUESTION_INSTRUCTIONS } from "./prompts";
import type { ChatRequest, GradeResponse, QuestionResponse, TutorRequest } from "./types";

/** Room for model, notation sheet, and one thread without cutting mid-equation. */
const CONTEXT_CHARS = 4800;

async function question(key: string, level: NonNullable<ReturnType<typeof levelById>>, body: TutorRequest): Promise<Response> {
  if (body.op !== "question") return Response.json({ error: "Unknown request" }, { status: 400 });
  const previous = body.previous ? clip(body.previous, 400) : "(none yet)";
  const user = `Scene context:\n${clip(renderLessonContext(body.context), CONTEXT_CHARS)}\n\nLevel: ${level.label}\nAim: ${level.aim}\nAlready asked, so write a different question: ${previous}`;
  const raw = await grokText(key, QUESTION_INSTRUCTIONS, user, "low");
  const parsed = readJson(raw) as Partial<QuestionResponse>;
  if (!parsed.prompt) return Response.json({ error: "Grok did not return a question" }, { status: 502 });
  return Response.json({ prompt: clip(parsed.prompt, 500) });
}

async function grade(key: string, level: NonNullable<ReturnType<typeof levelById>>, body: TutorRequest): Promise<Response> {
  if (body.op !== "grade") return Response.json({ error: "Unknown request" }, { status: 400 });
  if (!body.question || !body.answer?.trim()) return Response.json({ error: "Missing question or answer" }, { status: 400 });
  const user = `Scene context:\n${clip(renderLessonContext(body.context), CONTEXT_CHARS)}\n\nLevel: ${level.label}\nQuestion: ${clip(body.question, 500)}\nThe reader answered: ${clip(body.answer, 1000)}`;
  const raw = await grokText(key, GRADE_INSTRUCTIONS, user, "low");
  const parsed = readJson(raw) as Partial<GradeResponse> & { correct?: boolean };
  const verdict = gradeVerdict(parsed);
  if (!verdict || !parsed.note) {
    return Response.json({ error: "Grok did not grade that answer" }, { status: 502 });
  }
  return Response.json({ verdict, note: clip(parsed.note, 280) });
}

function gradeVerdict(parsed: Partial<GradeResponse> & { correct?: boolean }): GradeResponse["verdict"] | null {
  if (parsed.verdict === "right" || parsed.verdict === "partial" || parsed.verdict === "wrong") {
    return parsed.verdict;
  }
  // Older model replies used a boolean before the three-way verdict.
  if (typeof parsed.correct === "boolean") return parsed.correct ? "right" : "wrong";
  return null;
}

function clip(text: string, max: number): string {
  const clean = text.trim();
  if (clean.length <= max) return clean;
  return clean.slice(0, max);
}

export async function handleTutor(request: Request, key: string | undefined): Promise<Response> {
  const body = (await request.json()) as TutorRequest;
  if (body.op === "grade" && body.question && body.answer?.trim()) {
    const numeric = gradeByNumber(body.question, body.answer);
    if (numeric) return Response.json(numeric);
  }
  if (!key) return missingKey();
  const level = levelById(body.level);
  if (!level || !body.context) return Response.json({ error: "Missing level or scene" }, { status: 400 });

  try {
    if (body.op === "question") return await question(key, level, body);
    if (body.op === "grade") return await grade(key, level, body);
  } catch {
    return Response.json({ error: "Grok request failed" }, { status: 502 });
  }

  return Response.json({ error: "Unknown request" }, { status: 400 });
}

export async function handleChat(request: Request, key: string | undefined): Promise<Response> {
  if (!key) return missingKey();
  const body = (await request.json()) as ChatRequest;
  const card = body.question?.trim() ? clip(body.question, 500) : "None yet.";
  const instructions = buildChatInstructions();
  const readerMessage = clip(body.text ?? "", 800);
  const userBase = buildChatUserMessage({
    context: clip(renderLessonContext(body.context), CONTEXT_CHARS),
    time: body.t ?? 0,
    cardQuestion: card,
    readerMessage,
  });
  const rplContext = formatRplContext(RPL_GRAPH, readerMessage, 1400);
  const user = rplContext
    ? `${userBase}\n\nReliability Physics Library (RPL) context:\n${rplContext}`
    : userBase;

  const stream = new ReadableStream({
    async start(controller) {
      const enc = new TextEncoder();
      let raw = "";
      try {
        for await (const delta of grokStreamDeltas(key, instructions, user, "low")) {
          raw += delta;
          const partial = chatDisplayFromPartial(raw);
          controller.enqueue(enc.encode(`data: ${JSON.stringify({ partial })}\n\n`));
        }
        const reply = parseChatReply(raw);
        controller.enqueue(enc.encode(`data: ${JSON.stringify({ done: true, ...reply })}\n\n`));
        controller.close();
      } catch {
        controller.enqueue(enc.encode(`data: ${JSON.stringify({ error: "Grok request failed" })}\n\n`));
        controller.close();
      }
    },
  });

  return new Response(stream, {
    headers: {
      "Content-Type": "text/event-stream; charset=utf-8",
      "Cache-Control": "no-cache, no-transform",
      Connection: "keep-alive",
    },
  });
}
