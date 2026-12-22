/* Reusable retrieval-practice quiz widget */
document.addEventListener("DOMContentLoaded", () => {
  document.querySelectorAll(".quiz-q").forEach((qEl) => {
    const answerIdx = Number(qEl.dataset.answer);
    const fb = qEl.querySelector(".quiz-fb");
    const buttons = qEl.querySelectorAll(".quiz-opt");
    buttons.forEach((btn, idx) => {
      btn.addEventListener("click", () => {
        buttons.forEach((b) => b.classList.remove("correct", "wrong"));
        if (idx === answerIdx) {
          btn.classList.add("correct");
          fb.textContent = "Correct — " + (qEl.dataset.explain || "");
        } else {
          btn.classList.add("wrong");
          fb.textContent = "Not quite — try another option.";
        }
      });
    });
  });
});
