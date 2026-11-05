## multiple identities-------------------------------------------------------------
import argparse
import numpy as np
import matplotlib.pyplot as plt
import pandas as pd
import time
import os

start_time = time.time()
random_seed = 1


def simulate_dmvd_robots(
    n_r, n_i, rho_a, rho_b, g, sigma,
    max_time=1e5, return_states=False
):
    # Per-robot identity counts
    Da = np.zeros(n_r, dtype=int)
    Db = np.zeros(n_r, dtype=int)

    # half identities for a, half for b in dissemination.
    for k in range(n_r):
        if k % 2 != 0:
            Da[k] = (n_i + 1) // 2   # ceil(n_i/2)
            Db[k] = n_i - Da[k]
        else:
            Db[k] = (n_i + 1) // 2
            Da[k] = n_i - Db[k]

    Ea = np.zeros(n_r, dtype=int)
    Eb = np.zeros(n_r, dtype=int)

    alpha = 1.0 / (rho_a * g)
    beta = 1.0 / (rho_b * g)

    t = 0.0
    N_total = n_r * n_i

    while True:
        Da_tot = Da.sum()
        Db_tot = Db.sum()
        Ea_tot = Ea.sum()
        Eb_tot = Eb.sum()

        # Stopping condition
        A_tot = Da_tot + Ea_tot
        if not (0 < A_tot < N_total):
            break

        # Total rate kappa
        kappa = alpha * Da_tot + beta * Db_tot + sigma * Ea_tot + sigma * Eb_tot
        if kappa <= 0:
            break

        # Time step
        dt = np.random.exponential(1.0 / kappa)
        t += dt
        if t > max_time:
            break

        # Robot-level broadcast probabilities
        D_sum_robot = Da + Db
        r_a = np.zeros(n_r, dtype=float)
        r_b = np.zeros(n_r, dtype=float)
        mask = D_sum_robot > 0
        r_a[mask] = Da[mask] / D_sum_robot[mask]
        r_b[mask] = Db[mask] / D_sum_robot[mask]

        num_broadcasting = mask.sum()

        if num_broadcasting > 0:
            p_a = r_a.sum() / num_broadcasting
            p_b = r_b.sum() / num_broadcasting
        else:
            p_a = 0.0
            p_b = 0.0

        p_aa = p_a
        p_ab = p_b
        p_ba = p_a
        p_bb = p_b

        # Reaction propensities
        a1 = p_aa * alpha * Da_tot   # Da -> Ea
        a2 = p_ab * alpha * Da_tot   # Da -> Eb
        a3 = p_ba * beta  * Db_tot   # Db -> Ea
        a4 = p_bb * beta  * Db_tot   # Db -> Eb
        a5 = sigma * Ea_tot          # Ea -> Da
        a6 = sigma * Eb_tot          # Eb -> Db

        reactions = np.array([a1, a2, a3, a4, a5, a6], dtype=float)
        probs = reactions / kappa

        # Pick which reaction fires
        r = np.random.rand()
        cum = 0.0
        reaction_index = None
        for idx, pr in enumerate(probs):
            cum += pr
            if r < cum:
                reaction_index = idx
                break

        # Choose which robot executes the reaction, proportional to the relevant identity count.
        def choose_robot(weights):
            total = weights.sum()
            if total <= 0:
                return None
            x = np.random.randint(0, total)
            cum_w = 0
            for i, w in enumerate(weights):
                cum_w += w
                if x < cum_w:
                    return i
            return len(weights) - 1 

        # Apply the chosen reaction
        if reaction_index == 0:
            # Da -> Ea
            k = choose_robot(Da)
            if k is not None:
                Da[k] -= 1
                Ea[k] += 1

        elif reaction_index == 1:
            # Da -> Eb
            k = choose_robot(Da)
            if k is not None:
                Da[k] -= 1
                Eb[k] += 1

        elif reaction_index == 2:
            # Db -> Ea
            k = choose_robot(Db)
            if k is not None:
                Db[k] -= 1
                Ea[k] += 1

        elif reaction_index == 3:
            # Db -> Eb
            k = choose_robot(Db)
            if k is not None:
                Db[k] -= 1
                Eb[k] += 1

        elif reaction_index == 4:
            # Ea -> Da
            k = choose_robot(Ea)
            if k is not None:
                Ea[k] -= 1
                Da[k] += 1

        elif reaction_index == 5:
            # Eb -> Db
            k = choose_robot(Eb)
            if k is not None:
                Eb[k] -= 1
                Db[k] += 1

    if return_states:
        Da_tot = Da.sum()
        Db_tot = Db.sum()
        Ea_tot = Ea.sum()
        Eb_tot = Eb.sum()
        return t, Da_tot, Db_tot, Ea_tot, Eb_tot

    return t


def compute_metrics(
    n_r, n_i, rho_a, rho_b, g, sigma,
    reps, max_time, threshold=1
):
    all_runs = []

    times = []
    correct = 0
    undecided = 0
    wrong = 0

    N_total = n_r * n_i

    for rep in range(reps):
        t, Da, Db, Ea, Eb = simulate_dmvd_robots(
            n_r, n_i, rho_a, rho_b, g, sigma,
            max_time=max_time, return_states=True
        )

        times.append(t)
        A = Da + Ea  # total identities supporting opinion a

        if A >= threshold * N_total:
            correct += 1
        elif A <= (1 - threshold) * N_total:
            wrong += 1
        else:
            undecided += 1

        all_runs.append({
            "n_r": n_r,
            "n_i": n_i,
            "rep": rep,
            "t": int(round(t)),
            "cr": int(round(100 * A / N_total))
        })

    # summary metrics
    consensus_time = np.mean(times)
    correct_prob = 100 * correct / reps
    undecided_prob = 100 * undecided / reps
    wrong_prob = 100 * wrong / reps

    raw_df = pd.DataFrame(all_runs)
    return consensus_time, correct_prob, undecided_prob, wrong_prob, raw_df


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--metric", choices=["time", "accuracy", "both"], required=False)
    args = parser.parse_args()

    np.random.seed(random_seed)

    # Parameters
    rho_a = 1.0
    rho_b = 0.85
    g = 100
    sigma = 0.01
    max_time = 1e5
    reps = 100
    threshold = 1.0

    # Sweep n_i (identities per robot) and n_r (number of robots)
    n_i_list = list(range(1, 21)) 
    n_r_list = list(range(1, 21))

    heat_time = np.zeros((len(n_r_list), len(n_i_list)))
    heat_correct = np.zeros((len(n_r_list), len(n_i_list)))

    print(len(n_r_list), len(n_i_list), "- Progress:")

    csv_file = "gill_result.csv"

    # Load existing results if file already exists
    if os.path.exists(csv_file):
        df_existing = pd.read_csv(csv_file)
    else:
        df_existing = pd.DataFrame()

    for i, n_r in enumerate(n_r_list):
        for j, n_i in enumerate(n_i_list):

            # Check if this (n_r, n_i) already exists in file
            if not df_existing.empty:
                mask = (df_existing["n_r"] == n_r) & (df_existing["n_i"] == n_i)
                if mask.any():
                    # Use existing data to fill heatmaps
                    sub = df_existing[mask]
                    heat_time[i, j] = sub["t"].mean()
                    heat_correct[i, j] = sub["cr"].mean()

                    print("s", end="", flush=True)  # skipped
                    continue

            # Run simulation for new (n_r, n_i)
            consensus_time, correct_prob, _, _, raw_df = compute_metrics(
                n_r,
                n_i,
                rho_a, rho_b, g, sigma,
                reps=reps,
                max_time=max_time,
                threshold=threshold
            )

            heat_time[i, j] = consensus_time
            heat_correct[i, j] = correct_prob

            # Append this (n_r, n_i)'s runs to CSV
            raw_df.to_csv(
                csv_file,
                mode="a",
                header=not os.path.exists(csv_file),
                index=False
            )

            # Update df_existing in memory so if the same pair shows up again later in this run, it's still skipped
            if df_existing.empty:
                df_existing = raw_df.copy()
            else:
                df_existing = pd.concat([df_existing, raw_df], ignore_index=True)

            print("x", end="", flush=True)
        
        elapsed = time.time() - start_time
        print(f"[{elapsed:.0f}s] \n", end="")

    # elapsed = time.time() - start_time
    # print(f"\nTotal: {elapsed:.0f}s ")
    # -----------------------
    # HEATMAP: Consensus time
    # -----------------------
    if args.metric in ("time", "both"):
        plt.figure(figsize=(8, 6))
        im = plt.imshow(heat_time, origin="lower", cmap="magma_r")

        num_i = len(n_i_list)
        num_r = len(n_r_list)
        fsize = 14

        plt.xticks(np.arange(num_i), n_i_list, fontsize=fsize)
        plt.yticks(np.arange(num_r), n_r_list, fontsize=fsize)

        cbar = plt.colorbar(im)
        cbar.set_label("Consensus Time", fontsize=fsize)
        cbar.ax.tick_params(labelsize=fsize)

        plt.xlabel("Identities per robot (n_i)", fontsize=fsize)
        plt.ylabel("Number of robots (n_r)", fontsize=fsize)
        plt.title("Consensus Time", fontsize=fsize + 2)
        plt.tight_layout()

    # -----------------------
    # HEATMAP: Correct probability
    # -----------------------
    if args.metric in ("accuracy", "both"):

        plt.figure(figsize=(8, 6))
        im = plt.imshow(heat_correct, origin="lower", cmap="viridis_r")

        num_i = len(n_i_list)
        num_r = len(n_r_list)
        fsize = 14

        plt.xticks(np.arange(num_i), n_i_list, fontsize=fsize)
        plt.yticks(np.arange(num_r), n_r_list, fontsize=fsize)

        cbar = plt.colorbar(im)
        cbar.set_label("Correct decision probability", fontsize=fsize)
        cbar.ax.tick_params(labelsize=fsize)

        plt.xlabel("Identities per robot (n_i)", fontsize=fsize)
        plt.ylabel("Number of robots (n_r)", fontsize=fsize)

        for i in range(num_r):
            for j in range(num_i):
                value = heat_correct[i, j]
                plt.text(
                    j, i,
                    f"{int(round(value))}",
                    ha='center', va='center',
                    color='white', fontsize=10
                )

        plt.title("Correct Decision", fontsize=fsize + 2)
        plt.tight_layout()

    plt.show()


if __name__ == "__main__":
    main()
