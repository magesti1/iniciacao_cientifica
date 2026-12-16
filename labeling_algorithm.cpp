#include <bits/stdc++.h>

using namespace std;

struct Label
{
    int node;
    float reduced_cost;
    float time_consumed;

    bool operator>(const Label &a) const
    {
        if (this->reduced_cost != a.reduced_cost)
        {
            return this->reduced_cost > a.reduced_cost;
        }
        return this->time_consumed > a.time_consumed;
    }
    Label *prefix;
    bool ativo = true;
};

struct Tuple
{
    int no;
    float reduced_cost;
    float time;
};

struct CompareLabelPtr
{
    bool operator()(const Label *a, const Label *b) const
    {
        return *a > *b;
    }
};

vector<vector<Tuple>> adj;
vector<deque<Label>> rotulos;
const float maxTime = 16.0f;


void tDominaOuDominado(int v, Label &T)
{
    for(Label& Q : rotulos[v])
    {
        if(!Q.ativo) continue;

        if(T.reduced_cost == Q.reduced_cost && T.time_consumed == Q.time_consumed)
        {
            T.ativo = false;
        }
        else if(T.reduced_cost <= Q.reduced_cost && T.time_consumed <= Q.time_consumed)
        {
            Q.ativo = false;
        }
        else if(T.reduced_cost >= Q.reduced_cost && T.time_consumed >= Q.time_consumed)
        {
            T.ativo = false;
        }
    }
}

int main()
{
    // --- Instância de 8 nós (0 = s, 1..6 = clientes, 7 = t) ---
    int numNodes = 8;
    adj.resize(numNodes);
    rotulos.resize(numNodes);

    // Formato de Tuple: {destino, reduced_cost, time}
    // Saídas da origem (0 = s)
    adj[0].push_back({1, -3.0f, 3.0f});
    adj[0].push_back({2, -5.0f, 5.0f});
    adj[0].push_back({3, -2.0f, 2.0f});

    // Cliente 1
    adj[1].push_back({2, -3.0f, 4.0f});
    adj[1].push_back({4, -4.0f, 5.0f});
    adj[1].push_back({5, -2.0f, 3.0f});

    // Cliente 2
    adj[2].push_back({3, -1.0f, 2.0f});
    adj[2].push_back({4, -4.0f, 4.0f});
    adj[2].push_back({6, -3.0f, 6.0f});

    // Cliente 3 (fecha ciclo 1 -> 2 -> 3 -> 1)
    adj[3].push_back({1, -2.0f, 2.0f});
    adj[3].push_back({5, -4.0f, 4.0f});
    adj[3].push_back({7, -1.0f, 5.0f});

    // Cliente 4 (fecha ciclo 2 <-> 4)
    adj[4].push_back({2, -2.0f, 3.0f});
    adj[4].push_back({6, -3.0f, 3.0f});
    adj[4].push_back({7, -2.0f, 6.0f});

    // Cliente 5
    adj[5].push_back({4, -3.0f, 3.0f});
    adj[5].push_back({6, -2.0f, 2.0f});
    adj[5].push_back({7, -3.0f, 5.0f});

    // Cliente 6 (fecha ciclo 5 <-> 6)
    adj[6].push_back({5, -1.0f, 2.0f});
    adj[6].push_back({7, -4.0f, 4.0f});
    // ---------------------------------------------------------

    priority_queue<Label*, vector<Label*>, CompareLabelPtr> unprocessed;
    priority_queue<Label*, vector<Label*>, CompareLabelPtr> processed;
    
    Label zero;
    zero.node = 0;
    zero.reduced_cost = 0;
    zero.time_consumed = 0;
    zero.prefix = nullptr;

    rotulos[0].push_back(zero);
    unprocessed.push(&rotulos[0].back());

    while(!unprocessed.empty())
    {
        Label* Q = unprocessed.top();
        int last_node = Q->node;
        unprocessed.pop();

        if(!Q->ativo) continue;

        for (auto w : adj[last_node])
        {
            float total_time = Q->time_consumed + w.time;
            
            if(total_time <= maxTime) 
            {
                Label T; 
                T.node = w.no; 
                T.prefix = Q; 
                T.reduced_cost = Q->reduced_cost + w.reduced_cost; 
                T.time_consumed = total_time;
                tDominaOuDominado(w.no, T);

                if(T.ativo)
                {
                    rotulos[w.no].push_back(T);
                    unprocessed.push(&rotulos[w.no].back());
                }
            }
        }
        processed.push(Q);
    }

    cout << "======================\n";
    // Impressão dos rótulos que chegaram ao destino 
    for (Label l : rotulos[numNodes - 1])
    {
        if (l.ativo)
        {
            cout << "Destino t -> custo: " << l.reduced_cost
                 << " | tempo: " << l.time_consumed << " | rota: ";

            stack<int> p;
            Label *aux = &l;
            while(aux != nullptr) 
            {
                p.push(aux->node);
                aux = aux->prefix;
            }

            while(!p.empty()) { cout << p.top() << " "; p.pop(); }
            cout << "\n";
        }
    }

    return 0;
}