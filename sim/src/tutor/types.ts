import type { LevelId } from "./levels";
import type { LessonContext } from "../lessonContext";
import type { GroundedLink, LabGroundingSummary, LabPageId } from "../lab/labChatContext";

export type QuestionRequest = {
  op: "question";
  level: LevelId;
  context: LessonContext;
  previous?: string;
};

export type GradeRequest = {
  op: "grade";
  level: LevelId;
  context: LessonContext;
  question: string;
  answer: string;
};

export type TutorRequest = QuestionRequest | GradeRequest;

export type QuestionResponse = { prompt: string };

/** Fully right, partly right with a named gap, or wrong. */
export type GradeVerdict = "right" | "partial" | "wrong";

export type GradeResponse = { verdict: GradeVerdict; note: string };

export type ChatHistoryTurn = {
  role: "user" | "assistant";
  text: string;
};

export type DynamicsChatRequest = {
  mode?: "dynamics";
  text: string;
  t: number;
  context: LessonContext;
  question?: string;
};

export type LabChatRequest = {
  mode: "lab";
  page: LabPageId;
  text: string;
  history?: ChatHistoryTurn[];
};

export type ChatRequest = DynamicsChatRequest | LabChatRequest;

export type ChatReply = {
  text: string;
  t?: number | null;
  chart?: { title: string; y: string[]; x?: string | null } | null;
  grounded?: LabGroundingSummary;
  links?: GroundedLink[];
};
