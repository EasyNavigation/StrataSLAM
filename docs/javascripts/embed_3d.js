// A picture that links to a 3D page (class "strata-3d") opens it in its place, so nothing is loaded until it is asked for.
document.addEventListener("click", (event) => {
  const link = event.target.closest("a.strata-3d");
  if (!link || event.button || event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
  event.preventDefault();
  const frame = document.createElement("iframe");
  frame.src = link.href;
  frame.title = link.querySelector("img").alt;
  frame.className = "strata-3d";
  frame.allowFullscreen = true;
  link.replaceWith(frame);
});
