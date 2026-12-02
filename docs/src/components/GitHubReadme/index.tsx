import { useEffect, useState, type ReactNode } from "react";
import styles from "./styles.module.css";

type Props = {
  repository: string;
  /** The folder that holds the README, when it is not the top of the repository. */
  directory?: string;
};

const VIDEO_TYPES: Record<string, string> = { mp4: "video/mp4", webm: "video/webm" };

/**
 * GitHub sends the relative paths of a README as they were written. This points its images at the
 * files and its links at the pages on GitHub, and puts a player where an image links to a video.
 */
function hosted(readme: string, { repository, directory }: Props): string {
  const page = new DOMParser().parseFromString(readme, "text/html");
  const folder = directory ? `${directory}/` : "";
  const at = (root: string, path: string) => {
    // A full address, or a link to a heading of the README, stays as it is.
    if (/^([a-z][a-z0-9+.-]*:|\/\/|#)/i.test(path)) return path;
    // A path that starts with a slash is relative to the repository, any other path to the README.
    return new URL(path.startsWith("/") ? path.slice(1) : folder + path, root).href;
  };
  const file = (path: string) => at(`https://raw.githubusercontent.com/${repository}/HEAD/`, path);
  const view = (path: string) => at(`https://github.com/${repository}/blob/HEAD/`, path);

  page.querySelectorAll("img[src]").forEach((image) => {
    image.setAttribute("src", file(image.getAttribute("src") ?? ""));
  });
  page.querySelectorAll("a[href]").forEach((link) => {
    const target = link.getAttribute("href") ?? "";
    const poster = link.querySelector("img");
    const type = VIDEO_TYPES[target.split(/[?#]/)[0].split(".").pop()?.toLowerCase() ?? ""];
    if (!poster || !type) {
      link.setAttribute("href", view(target));
      return;
    }
    const video = page.createElement("video");
    for (const name of ["controls", "loop", "muted", "playsinline"]) video.setAttribute(name, "");
    video.setAttribute("preload", "metadata");
    video.setAttribute("poster", poster.getAttribute("src") ?? "");
    video.setAttribute("aria-label", poster.getAttribute("alt") ?? "");
    // GitHub serves every file as plain bytes, so the player is told the format here.
    const source = page.createElement("source");
    source.setAttribute("src", file(target));
    source.setAttribute("type", type);
    video.append(source);
    link.replaceWith(video);
  });
  return page.body.innerHTML;
}

/** A README on GitHub as GitHub renders it, loaded when the page is shown. */
export default function GitHubReadme({ repository, directory }: Props): ReactNode {
  const [readme, setReadme] = useState<string>();
  useEffect(() => {
    const headers = { Accept: "application/vnd.github.html" };
    const folder = directory ? `/${directory}` : "";
    fetch(`https://api.github.com/repos/${repository}/readme${folder}`, { headers }).then(async (response) => {
      if (response.ok) setReadme(hosted(await response.text(), { repository, directory }));
    });
  }, [repository, directory]);
  // The page links to the README until GitHub has sent it, and keeps the link if GitHub refuses.
  if (readme === undefined) {
    const location = directory ? `${repository}/tree/HEAD/${directory}` : repository;
    return <a href={`https://github.com/${location}#readme`}>The README of {directory ? `${repository}/${directory}` : repository} on GitHub</a>;
  }
  return <div className={styles.readme} dangerouslySetInnerHTML={{ __html: readme }} />;
}
