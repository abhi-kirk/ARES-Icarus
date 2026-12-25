/**
 * Fetches a Lab JSON dataset from the R2-backed Worker endpoint first
 * (`/api/lab/datasets/<name>`), falling back to local static `/lab-data/<name>`
 * when running Vite without seeded R2 datasets.
 */
export async function fetchLabDataset(name: string): Promise<unknown | null> {
  const safeName = encodeURIComponent(name);
  try {
    const apiRes = await fetch(`/api/lab/datasets/${safeName}`);
    if (apiRes.ok) {
      const contentType = apiRes.headers.get("content-type") ?? "";
      if (contentType.includes("json")) return (await apiRes.json()) as unknown;
    }
  } catch {
    // Fall through to local static file
  }
  try {
    const staticRes = await fetch(`/lab-data/${safeName}`);
    if (!staticRes.ok) return null;
    const contentType = staticRes.headers.get("content-type") ?? "";
    if (!contentType.includes("json")) return null;
    return (await staticRes.json()) as unknown;
  } catch {
    return null;
  }
}
