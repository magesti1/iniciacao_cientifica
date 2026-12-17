#include <bits/stdc++.h>

using namespace std;

int S;
int TOTAL;

struct Label
{
    int node;
    double reduced_cost;
    double time_consumed;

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
    double reduced_cost;
    double time;
};

struct CompareLabelPtr
{
    bool operator()(const Label *a, const Label *b) const
    {
        return *a > *b;
    }
};

struct ArcoMatriz
{
    bool permitido = false;
    double reduced_cost = 0;
    double time = 0;
    double custo_trator = numeric_limits<double>::infinity();
};

vector<vector<Tuple>> adj;
vector<vector<ArcoMatriz>> matrizAdj;
vector<deque<Label>> rotulos;
double maxTime;

bool isRua(int ponto)
{
    if (adj.empty() || ponto < 0 || ponto >= S)
        return false;

    return any_of(adj[S].begin(), adj[S].end(),
                  [ponto](const Tuple &arco) { return arco.no == ponto; });
}

bool isCampo(int ponto)
{
    return !adj.empty() && ponto >= 0 && ponto < S && !isRua(ponto);
}

vector<string> separarCampos(string linha)
{
    if (!linha.empty() && linha.back() == '\r')
        linha.pop_back();
    istringstream entrada(linha);
    vector<string> campos;
    string campo;
    while (getline(entrada, campo, ','))
        campos.push_back(campo);
    return campos;
}

void lerInstancia(const string &caminho)
{
    ifstream arquivo(caminho);
    string linha;
    if (!getline(arquivo, linha))
        throw runtime_error("Não foi possível ler " + caminho);

    const auto cabecalho = separarCampos(linha);
    unordered_map<string, size_t> colunas;
    for (size_t i = 0; i < cabecalho.size(); ++i)
        colunas.emplace(cabecalho[i], i);

    auto campo = [&colunas](const vector<string> &registro, const string &nome) -> const string &
    {
        return registro.at(colunas.at(nome));
    };

    while (getline(arquivo, linha))
    {
        const auto registro = separarCampos(linha);
        const string &tipo = campo(registro, "tipo");
        if (tipo == "info")
        {
            const string &chave = campo(registro, "chave");
            if (chave == "deposito")
                S = stoi(campo(registro, "valor"));
            else if (chave == "limite_voo")
                maxTime = stod(campo(registro, "valor"));
        }
        else if (tipo == "arco" && campo(registro, "permitido") == "1")
        {
            if (adj.empty())
            {
                // O CSV usa o mesmo depósito para partida e chegada.
                TOTAL = S + 2;
                adj.resize(TOTAL);
                matrizAdj.assign(TOTAL, vector<ArcoMatriz>(TOTAL));
                rotulos.resize(TOTAL);
            }
            int i = stoi(campo(registro, "origem"));
            int j = stoi(campo(registro, "destino"));
            if (j == S)
                j = TOTAL - 1;
            ArcoMatriz &arco = matrizAdj.at(i).at(j);
            arco.permitido = true;
            arco.reduced_cost = stod(campo(registro, "custo_reduzido"));
            arco.time = stod(campo(registro, "custo_voo"));
            const string &custoTrator = campo(registro, "custo_trator");
            if (!custoTrator.empty())
                arco.custo_trator = stod(custoTrator);
            adj.at(i).push_back({j, arco.reduced_cost, arco.time});
        }
    }
    if (adj.empty())
        throw runtime_error("O CSV não contém arcos permitidos.");
}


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


bool caminhaoConsegue(Label &T)
{
    int initial_node;
    Label *aux = &T;
    while(aux->prefix->prefix != nullptr) 
    {
        aux = aux->prefix;
    }
    initial_node = aux->node;
    if(matrizAdj[initial_node][T.node].custo_trator > T.time_consumed) return false;
    else return true;
}


int main(int argc, char *argv[])
{
    if (argc != 2)
    {
        cerr << "Uso: " << argv[0] << " caminho/para/pricing.csv\n";
        return 1;
    }
    try
    {
        lerInstancia(argv[1]);
    }
    catch (const exception &erro)
    {
        cerr << "Erro ao ler a instância: " << erro.what() << '\n';
        return 1;
    }

    priority_queue<Label*, vector<Label*>, CompareLabelPtr> unprocessed;
    priority_queue<Label*, vector<Label*>, CompareLabelPtr> processed;
    
    Label zero;
    zero.node = S;
    zero.reduced_cost = 0;
    zero.time_consumed = 0;
    zero.prefix = nullptr;

    rotulos[S].push_back(zero);
    unprocessed.push(&rotulos[S].back());

    while(!unprocessed.empty())
    {
        Label* Q = unprocessed.top();
        int last_node = Q->node;
        unprocessed.pop();
        if(!Q->ativo) continue;

        for (auto w : adj[last_node])
        {
            double total_time = Q->time_consumed + w.time;
            if(total_time <= maxTime) 
            {
                Label T; 
                T.node = w.no; 
                T.prefix = Q; 
                T.reduced_cost = Q->reduced_cost + w.reduced_cost; 
                T.time_consumed = total_time;
                if(isCampo(Q->node) && isRua(T.node))
                   if(!caminhaoConsegue(T)) continue; 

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
    for (Label l : rotulos[TOTAL - 1])
    {
        if (l.ativo && l.reduced_cost < 0)
        {
            cout << "Destino t -> custo: " << l.reduced_cost
                 << " | tempo: " << l.time_consumed << " | rota: ";
            stack<int> p;
            Label *aux = &l;
            int lancamento = S;
            while(aux != nullptr) 
            {
                if (aux->prefix && aux->prefix->node == S)
                    lancamento = aux->node;
                p.push(aux->node);
                aux = aux->prefix;
            }
            while(!p.empty()) { cout << p.top() << " "; p.pop(); }
            cout << "\n";
            const int recolhimento = l.prefix->node;
            const double custoCaminhao = lancamento == recolhimento
                ? 0.0 : matrizAdj[lancamento][recolhimento].custo_trator;
            cout << "Custo caminhão: " << custoCaminhao << "\n";
            cout << "Custo drone: " << l.time_consumed << "\n";
        }
    }

    return 0;
}
