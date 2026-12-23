/*
BodySlide and Outfit Studio
See the included LICENSE file
*/
#include "GLPanel.h"
#include "OutfitStudioFrame.h"
#include "ShapeTreeItems.h"
#include "components/ShrinkwrapSession.h"
#include "components/TweakBrush.h"
#include <algorithm>
#include <cmath>
#include <wx/scrolwin.h>
#include <wx/wx.h>

namespace {
using namespace AdaptiveShrinkwrap;
using Spin = wxSpinCtrlDouble;

class ShrinkwrapDialog final : public wxDialog {
	wxGLPanel& editorView;
	std::vector<std::string> names;
	wxGLCanvas* canvas;
	std::unique_ptr<wxGLContext> context;
	GLSurface view;
	Mesh* target = nullptr;
	Session session;
	Faces faces;
	std::vector<size_t> masked, selected;
	Surface attachment;
	ProjectionSurface projection;
	int prepared = -1;
	wxChoice *preview, *operation, *layer, *reference, *region, *regionSource, *behavior, *along, *contact, *body, *direction, *cast, *side;
	wxCheckBox *showCage, *localAxes, *showRegions, *showSections;
	wxStaticText* message;
	wxButton* apply;
	Spin *center[3], *angles[3], *size[3], *resolution[3], *axis[3], *falloff, *strength, *influence, *reach, *rows, *distance, *offset, *alignment;
	wxScrolledWindow* panel;
	wxBoxSizer* controls;
	bool editing = false;
	int hover = -1;
	int handleType = -1;
	bool localHandles = false;
	wxPoint last;
	Mesh handles;
	TB_XForm brush;
	UndoStateProject stroke;
	TweakPickInfo pick;
	Points before;
	float handleSize = 1;
	bool dragging = false;
	Vector3 pivot;
	GizmoFrame frame;
	wxBoxSizer* Row(const wxString& label);
	wxChoice* Choice(const wxString& label, const wxArrayString& items, int initial = 0);
	Spin* Number(wxBoxSizer* row, double value, double min, double max, double step = .1);
	wxCheckBox* Check(const wxString& label, bool on);
	template<class F>
	void Button(wxBoxSizer* row, const wxString& label, F action) {
		auto button = new wxButton(panel, wxID_ANY, label, wxDefaultPosition, wxDefaultSize, wxBU_EXACTFIT);
		row->Add(button, 1, wxALL, 2);
		button->Bind(wxEVT_BUTTON, [action](wxCommandEvent&) { action(); });
	}
	void Place(const Points& rest);
	void Heading(const wxString& label) {
		auto text = new wxStaticText(panel, wxID_ANY, label);
		text->SetFont(text->GetFont().Bold());
		controls->Add(text, 0, wxLEFT | wxTOP, 9);
	}
	void SelectLayer();
	void BindRegions(bool add);
	void InspectRegion();
	void Slice();
	void PreviewResult();
	void ErrorText(const wxString& reason) {
		message->SetLabel(reason);
		apply->Disable();
	}
	Mesh* Solid(const std::string& name, const Points& vertices, const Faces& triangles, Vector3 color);
	void PointsOverlay(const std::string& name, const Points& points, Vector3 color, int level);
	void Draw();
	void Gizmo();
	void Paint(wxPaintEvent&);
	void Down(wxMouseEvent&);
	void Motion(wxMouseEvent&);
	void Finish(bool cancel);
	int Hit(wxPoint pos);
	Vector3 World(Vector3 p) const { return session.grid.center + session.grid.rotation * p; }

public:
	ShrinkwrapDialog(wxWindow* parent, wxGLPanel& source, Mesh& mesh);
	~ShrinkwrapDialog() override {
		if (canvas->HasCapture())
			canvas->ReleaseMouse();
		if (target)
			view.Cleanup();
		editorView.gls.SetContext();
	}
	void EndModal(int code) override {
		// GTK requires the canvas to remain shown while its GL resources are freed.
		if (canvas->HasCapture())
			canvas->ReleaseMouse();
		if (target) {
			view.Cleanup();
			target = nullptr;
		}
		wxDialog::EndModal(code);
	}
	bool Changes(Mesh& mesh, UndoStateShape& change);
};

wxBoxSizer* ShrinkwrapDialog::Row(const wxString& label) {
	auto row = new wxBoxSizer(wxHORIZONTAL);
	controls->Add(row, 0, wxEXPAND | wxLEFT | wxRIGHT, 5);
	if (!label.empty())
		row->Add(new wxStaticText(panel, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL | wxALL, 4);
	return row;
}
wxChoice* ShrinkwrapDialog::Choice(const wxString& label, const wxArrayString& items, int initial) {
	auto choice = new wxChoice(panel, wxID_ANY, wxDefaultPosition, wxDefaultSize, items);
	choice->SetSelection(initial);
	choice->SetMinSize(FromDIP(wxSize(135, -1)));
	Row(label)->Add(choice, 1, wxALL, 2);
	return choice;
}
Spin* ShrinkwrapDialog::Number(wxBoxSizer* row, double value, double min, double max, double step) {
	auto spin = new Spin(panel, wxID_ANY, wxEmptyString, wxDefaultPosition, FromDIP(wxSize(90, -1)), wxSP_ARROW_KEYS, min, max, value, step);
	spin->SetDigits(step == 1 ? 0 : 4);
	row->Add(spin, 1, wxALL, 2);
	return spin;
}
wxCheckBox* ShrinkwrapDialog::Check(const wxString& label, bool on) {
	auto check = new wxCheckBox(panel, wxID_ANY, label);
	check->SetValue(on);
	Row({})->Add(check, 0, wxALL, 4);
	return check;
}

ShrinkwrapDialog::ShrinkwrapDialog(wxWindow* parent, wxGLPanel& source, Mesh& mesh)
	: wxDialog(parent, wxID_ANY, _("Adaptive Shrinkwrap") + " - " + wxString::FromUTF8(mesh.shapeName), wxDefaultPosition, wxDefaultSize, wxDEFAULT_DIALOG_STYLE | wxRESIZE_BORDER)
	, editorView(source) {
	auto main = new wxBoxSizer(wxHORIZONTAL);
	auto left = new wxBoxSizer(wxVERTICAL);
	main->Add(left, 1, wxEXPAND | wxALL, 5);
	canvas = new wxGLCanvas(this, GLSurface::GetGLAttribs());
	context = std::make_unique<wxGLContext>(canvas, nullptr, &GLSurface::GetGLContextAttribs());
	left->Add(canvas, 1, wxEXPAND);
	left->Add(new wxStaticText(this, wxID_ANY, _("Click to select, Shift to add, Ctrl to toggle. Drag a handle to transform.")), 0, wxALL, 4);
	left->Add(new wxStaticText(this, wxID_ANY, _("Right drag to orbit, middle drag to pan, wheel to zoom. Esc cancels a drag.")), 0, wxLEFT, 4);
	message = new wxStaticText(this, wxID_ANY, "", wxDefaultPosition, wxDefaultSize, wxST_NO_AUTORESIZE);
	left->Add(message, 0, wxEXPAND | wxALL, 5);
	auto buttons = new wxBoxSizer(wxHORIZONTAL);
	auto fit = new wxButton(this, wxID_ANY, _("Frame target"));
	buttons->Add(fit);
	buttons->AddStretchSpacer();
	apply = new wxButton(this, wxID_APPLY, _("Apply"));
	apply->Disable();
	buttons->Add(apply);
	buttons->Add(new wxButton(this, wxID_CANCEL, _("Cancel")));
	left->Add(buttons, 0, wxEXPAND);
	panel = new wxScrolledWindow(this, wxID_ANY, wxDefaultPosition, FromDIP(wxSize(410, -1)), wxVSCROLL);
	panel->SetScrollRate(0, FromDIP(15));
	controls = new wxBoxSizer(wxVERTICAL);
	panel->SetSizer(controls);
	main->Add(panel, 0, wxEXPAND | wxALL, 5);
	auto original = ReadMesh(mesh, 1);
	faces = std::move(original.faces);
	for (int i = 0; i < mesh.nVerts; ++i)
		if (mesh.mask && mesh.mask[i] > 0)
			masked.push_back(i);
	Vector3 low = original.vertices.front(), high = low;
	for (auto p : original.vertices)
		for (int k = 0; k < 3; k++) {
			low[k] = std::min(low[k], p[k]);
			high[k] = std::max(high[k], p[k]);
		}
	preview = Choice(_("Preview"), {_("Lattice only"), _("Lattice + attachments"), _("Preserve sections")});
	Heading(_("Lattice"));
	showCage = Check(_("Show cage"), true);
	operation = Choice(_("Transform"), {_("Move"), _("Rotate"), _("Scale")});
	localAxes = Check(_("Use lattice axes"), true);
	layer = Choice(_("Layer through last point"), {"U", "V", "W"});
	auto row = Row({});
	Button(row, _("Select layer"), [this] { SelectLayer(); });
	Button(row, _("Clear selection"), [this] {
		selected.clear();
		Draw();
	});
	Button(row, _("Reset edits"), [this] {
		session.cage.ResetEdits();
		PreviewResult();
	});
	strength = Number(Row(_("Strength")), 1, 0, 1, .05);
	auto position = Row(_("Center XYZ"));
	auto rotation = Row(_("Degrees XYZ"));
	auto dimensions = Row(_("Size UVW"));
	auto counts = Row(_("Points UVW"));
	int longest = 0, shortest = 0;
	for (int k = 0; k < 3; k++) {
		center[k] = Number(position, (high[k] + low[k]) * .5, -100000, 100000);
		angles[k] = Number(rotation, 0, -360, 360, 1);
		size[k] = Number(dimensions, std::max(.01f, (high[k] - low[k]) * 1.05f), .0001, 100000);
		resolution[k] = Number(counts, 3, 2, 16, 1);
		if (size[k]->GetValue() > size[longest]->GetValue())
			longest = k;
		if (size[k]->GetValue() < size[shortest]->GetValue())
			shortest = k;
	}
	falloff = Number(Row(_("Exterior falloff")), 1, .0001, 100000);
	Button(Row({}), _("Create cage (resets edits and sections)"), [this] { Place(session.cage.Rest()); });
	wxArrayString choices;
	choices.Add(_("(None)"));
	for (auto m : source.gls.GetMeshesFiltered())
		if (m != &mesh && m->nTris > 0) {
			names.push_back(m->shapeName);
			choices.Add(wxString::FromUTF8(m->shapeName));
		}
	Heading(_("Attachments"));
	reference = Choice(_("Attach to"), choices);
	regionSource = Choice(_("Region from"), {_("Masked vertices"), _("First section"), _("Last section"), _("Selected cage points")});
	behavior = Choice(_("Behavior"), {_("Follow"), _("Snap"), _("Rigid")});
	influence = Number(Row(_("Influence")), 1, 0, 1, .05);
	reach = Number(Row(_("Bind distance")), 10, .0001, 100000);
	region = Choice(_("Attachment"), {_("(New)")});
	row = Row({});
	Button(row, _("Add"), [this] { BindRegions(true); });
	Button(row, _("Rebind all"), [this] { BindRegions(false); });
	Button(row, _("Remove"), [this] {
		int i = region->GetSelection();
		if (i > 0) {
			session.regions.erase(session.regions.begin() + i - 1);
			region->Delete(i);
			region->SetSelection(0);
			PreviewResult();
		}
	});
	showRegions = Check(_("Highlight selected attachment"), true);
	Heading(_("Sections"));
	along = Choice(_("Section order"), {"+U", "+V", "+W"}, longest);
	contact = Choice(_("Contact side"), {"-U", "+U", "-V", "+V", "-W", "+W"}, 2 * (shortest == longest ? (longest + 1) % 3 : shortest));
	rows = Number(Row(_("Sections")), 8, 2, 2048, 1);
	Button(Row({}), _("Build sections from rest shape"), [this] { Slice(); });
	showSections = Check(_("Show contact and width landmarks"), false);
	Heading(_("Projection"));
	body = Choice(_("Project onto"), choices);
	direction = Choice(_("Direction"), {_("Off"), _("Model XYZ"), _("Lattice UVW"), _("Source normal"), _("Reference normal"), _("Nearest surface")});
	row = Row(_("Vector"));
	for (int k = 0; k < 3; ++k)
		axis[k] = Number(row, k == 2 ? -1 : 0, -10000, 10000);
	cast = Choice(_("Cast"), {_("Positive"), _("Negative"), _("Both")}, 2);
	side = Choice(_("Faces"), {_("Both"), _("Front"), _("Back")});
	distance = Number(Row(_("Max distance")), 10, .0001, 100000);
	offset = Number(Row(_("Offset")), 0, -100000, 100000, .01);
	alignment = Number(Row(_("Normal alignment")), 0, 0, 1, .05);
	SetSizer(main);
	auto screen = wxGetClientDisplayRect();
	auto initial = FromDIP(wxSize(1100, 740));
	SetSize(std::min(initial.x, screen.width), std::min(initial.y, screen.height));
	CentreOnParent();
	panel->FitInside();
	Place(original.vertices);
	canvas->Bind(wxEVT_PAINT, &ShrinkwrapDialog::Paint, this);
	canvas->Bind(wxEVT_SIZE, [this](wxSizeEvent& e) {
		if (target && e.GetSize().x > 0 && e.GetSize().y > 0) {
			view.SetSize(e.GetSize().x, e.GetSize().y);
			canvas->Refresh(false);
		}
		e.Skip();
	});
	canvas->Bind(wxEVT_LEFT_DOWN, &ShrinkwrapDialog::Down, this);
	canvas->Bind(wxEVT_MOTION, &ShrinkwrapDialog::Motion, this);
	canvas->Bind(wxEVT_LEFT_UP, [this](wxMouseEvent&) { Finish(false); });
	canvas->Bind(wxEVT_MOUSE_CAPTURE_LOST, [this](wxMouseCaptureLostEvent&) { Finish(true); });
	canvas->Bind(wxEVT_MOUSEWHEEL, [this](wxMouseEvent& e) {
		if (target && !dragging) {
			view.DollyCamera(e.GetWheelRotation());
			Draw();
		}
	});
	for (auto event : {wxEVT_MIDDLE_DOWN, wxEVT_RIGHT_DOWN})
		canvas->Bind(event, [this](wxMouseEvent& e) { last = e.GetPosition(); });
	Bind(wxEVT_CHAR_HOOK, [this](wxKeyEvent& e) {
		if (dragging && e.GetKeyCode() == WXK_ESCAPE)
			Finish(true);
		else
			e.Skip();
	});
	fit->Bind(wxEVT_BUTTON, [this](wxCommandEvent&) {
		if (target) {
			view.FrameModelPoints(session.Result());
			Draw();
		}
	});
	apply->Bind(wxEVT_BUTTON, [this](wxCommandEvent&) {
		if (!dragging)
			EndModal(wxID_OK);
	});
	panel->Bind(wxEVT_CHOICE, [this](wxCommandEvent& e) {
		if (e.GetEventObject() == operation || e.GetEventObject() == layer || e.GetEventObject() == regionSource || e.GetEventObject() == along || e.GetEventObject() == contact) {
			Draw();
			return;
		}
		if (e.GetEventObject() == region)
			InspectRegion();
		else if (e.GetEventObject() == reference) {
			if (!session.regions.empty())
				BindRegions(false);
			else
				PreviewResult();
		}
		else
			PreviewResult();
	});
	panel->Bind(wxEVT_CHECKBOX, [this](wxCommandEvent&) { Draw(); });
	for (auto field : {strength, influence, distance, offset, alignment, axis[0], axis[1], axis[2]})
		field->Bind(wxEVT_TEXT, [this](wxCommandEvent&) {
			if (!editing)
				PreviewResult();
		});
}

void ShrinkwrapDialog::Place(const Points& rest) {
	Grid grid;
	for (int k = 0; k < 3; k++) {
		grid.center[k] = center[k]->GetValue();
		grid.dimensions[k] = size[k]->GetValue();
		grid.count[k] = int(resolution[k]->GetValue());
		Vector3 angle;
		angle[k] = angles[k]->GetValue() * .01745329252;
		grid.rotation = nifly::RotVecToMat(angle) * grid.rotation;
	}
	grid.falloff = falloff->GetValue();
	if (!session.Place(grid, rest))
		return ErrorText(_("Invalid cage or target geometry."));
	selected.clear();
	hover = -1;
	if (target)
		view.ClearOverlays();
	handleType = -1;
	if (preview->GetSelection() == 2)
		preview->SetSelection(1);
	PreviewResult();
}
void ShrinkwrapDialog::SelectLayer() {
	if (selected.empty())
		return;
	int k = layer->GetSelection();
	auto& count = session.grid.count;
	int stride = k == 0 ? 1 : k == 1 ? count[0] : count[0] * count[1];
	auto index = [&](size_t i) { return i / stride % count[k]; };
	auto active = index(selected.back());
	selected.clear();
	for (size_t i = 0; i < session.cage.Controls().size(); ++i)
		if (index(i) == active)
			selected.push_back(i);
	Draw();
}
void ShrinkwrapDialog::InspectRegion() {
	int n = region->GetSelection();
	if (n > 0) {
		auto& r = session.regions[n - 1];
		editing = true;
		influence->SetValue(r.weight);
		behavior->SetSelection(r.rigid ? 2 : r.mode == Mode::Snap ? 1 : 0);
		editing = false;
	}
	PreviewResult();
}
void ShrinkwrapDialog::BindRegions(bool add) {
	int id = reference->GetSelection();
	Mesh* mesh = id > 0 ? editorView.GetMesh(names[id - 1]) : nullptr;
	if (!mesh)
		return ErrorText(_("Choose an attachment reference."));
	Surface next = ReadReference(*mesh, id);
	Region r;
	if (add) {
		switch (regionSource->GetSelection()) {
			case 0: r.indices = masked; break;
			case 1:
			case 2:
				if (session.sections.empty())
					return ErrorText(_("Build sections first."));
				r.indices = (regionSource->GetSelection() == 1 ? session.sections.front() : session.sections.back()).members;
				break;
			case 3: {
				const auto& g = session.grid;
				for (size_t i = 0; i < session.cage.Rest().size(); ++i) {
					auto p = (g.rotation.Transpose() * (session.cage.Rest()[i] - g.center)).ComponentDivide(g.dimensions);
					int cell[3];
					for (int k = 0; k < 3; ++k)
						cell[k] = int(std::round(std::clamp(p[k] + .5f, 0.f, 1.f) * (g.count[k] - 1)));
					auto j = session.cage.Index(cell[0], cell[1], cell[2]);
					if (std::find(selected.begin(), selected.end(), j) != selected.end())
						r.indices.push_back(i);
				}
				break;
			}
		}
		if (r.indices.empty())
			return ErrorText(_("The chosen region contains no vertices."));
		for (auto& old : session.regions)
			for (auto i : old.indices)
				if (std::binary_search(r.indices.begin(), r.indices.end(), i))
					return ErrorText(_("Attachment regions must not overlap."));
		if (!session.Bind(r, next, reach->GetValue()))
			return ErrorText(_("Cannot bind region. Check the reference and distance."));
	}
	if (!add || attachment.key != next.key) {
		std::vector<Region> rebound;
		for (auto& old : session.regions) {
			Region copy;
			copy.indices = old.indices;
			copy.weight = old.weight;
			copy.rigid = old.rigid;
			copy.mode = old.mode;
			if (!session.Bind(copy, next, reach->GetValue()))
				return ErrorText(_("Cannot rebind. Check the reference and distance."));
			rebound.push_back(std::move(copy));
		}
		session.regions.swap(rebound);
	}
	view.DeleteMesh("attachment");
	attachment = std::move(next);
	if (add) {
		session.regions.push_back(std::move(r));
		region->SetSelection(region->Append(regionSource->GetStringSelection() + wxString::Format(" (%zu)", session.regions.back().indices.size())));
	}
	if (preview->GetSelection() == 0)
		preview->SetSelection(1);
	PreviewResult();
}
void ShrinkwrapDialog::Slice() {
	int c = contact->GetSelection();
	if (!session.Slice(faces, along->GetSelection(), c / 2, c % 2 ? 1 : -1, int(rows->GetValue())))
		return ErrorText(_("Cannot form sections. Check the axes or use fewer rows."));
	preview->SetSelection(2);
	showSections->SetValue(true);
	PreviewResult();
}

void ShrinkwrapDialog::PreviewResult() {
	if (!target || editing)
		return;
	int i = region->GetSelection();
	if (i > 0) {
		auto& r = session.regions[i - 1];
		r.weight = influence->GetValue();
		r.rigid = behavior->GetSelection() == 2;
		r.mode = behavior->GetSelection() == 1 ? Mode::Snap : Mode::Follow;
	}
	auto mode = static_cast<Preview>(preview->GetSelection());
	PathOptions options;
	options.direction = static_cast<Direction>(direction->GetSelection());
	options.ray.direction = static_cast<AABBTree::RayDirection>(cast->GetSelection());
	options.ray.side = static_cast<AABBTree::RaySide>(side->GetSelection());
	options.ray.maxDistance = distance->GetValue();
	options.alignment = alignment->GetValue();
	options.offset = offset->GetValue();
	bool projecting = mode == Preview::Sections && options.direction != Direction::None;
	for (int k = 0; k < 3; ++k) {
		options.axis[k] = axis[k]->GetValue();
		axis[k]->Enable(projecting && (options.direction == Direction::Model || options.direction == Direction::Lattice));
	}
	cast->Enable(projecting && options.direction != Direction::Nearest);
	for (auto field : std::initializer_list<wxWindow*>{distance, side, offset, alignment})
		field->Enable(projecting);
	int ref = reference->GetSelection(), id = body->GetSelection();
	auto fail = [&](const wxString& reason) {
		ErrorText(reason);
		Draw();
	};
	if (mode != Preview::Cage && !session.regions.empty() && (!ref || attachment.key != uint64_t(ref)))
		return fail(_("Select a reference and rebind attachments."));
	if (mode == Preview::Sections && session.sections.empty())
		return fail(_("Build sections first."));
	if (projecting && !id)
		return fail(_("Choose a projection surface."));
	for (auto name : {"attachment", "projection"})
		if (auto m = view.GetMesh(name))
			m->bVisible = false;
	if (mode != Preview::Cage && ref && attachment.key == uint64_t(ref)) {
		auto m = view.GetMesh("attachment");
		if (!m)
			m = Solid("attachment", attachment.vertices, attachment.faces, {.46f, .55f, .69f});
		m->bVisible = true;
	}
	if (projecting && id != prepared) {
		auto mesh = editorView.GetMesh(names[id - 1]);
		if (!mesh)
			return fail(_("Projection reference is missing."));
		auto s = ReadReference(*mesh, id);
		if (!projection.Reset(s))
			return fail(_("Invalid projection surface."));
		Solid("projection", s.vertices, s.faces, {.49f, .52f, .55f});
		prepared = id;
	}
	if (projecting)
		view.GetMesh("projection")->bVisible = id != ref || attachment.key != uint64_t(ref);
	auto status = session.Evaluate(mode, strength->GetValue(), attachment, &projection, options);
	if (!status)
		return fail(status.error == Error::Miss ? _("Projection missed. Check direction, side and distance.") : _("Cannot deform. Check the attachment, sections and direction."));
	std::copy(session.Result().begin(), session.Result().end(), target->verts.get());
	target->QueueUpdate(Mesh::UpdateType::Position);
	target->FacetNormals();
	message->SetLabel("");
	apply->Enable();
	Draw();
}

Mesh* ShrinkwrapDialog::Solid(const std::string& name, const Points& vertices, const Faces& triangles, Vector3 color) {
	view.SetContext();
	auto m = new Mesh();
	m->shapeName = name;
	m->nVerts = int(vertices.size());
	m->nTris = int(triangles.size());
	m->verts = std::make_unique<Vector3[]>(m->nVerts);
	m->norms = std::make_unique<Vector3[]>(m->nVerts);
	m->tris = std::make_unique<nifly::Triangle[]>(m->nTris);
	std::copy(vertices.begin(), vertices.end(), m->verts.get());
	std::copy(triangles.begin(), triangles.end(), m->tris.get());
	m->FacetNormals();
	m->color = color;
	m->material = view.GetPrimitiveMaterial();
	m->bPrimitive = true;
	m->doublesided = true;
	m->rendermode = Mesh::RenderMode::LitSolid;
	m->CreateBuffers();
	view.AddMesh(m);
	return m;
}

void ShrinkwrapDialog::Paint(wxPaintEvent&) {
	wxPaintDC dc(canvas);
	if (!IsShownOnScreen() || session.Result().empty())
		return;
	if (!target) {
		if (!context->IsOK() || !canvas->SetCurrent(*context))
			return ErrorText(_("Unable to start the OpenGL preview."));
		view.Initialize(canvas, context.get());
		auto sz = canvas->GetClientSize();
		view.SetStartingView({0, 0, -10}, {15, 0, 0}, sz.x, sz.y);
		view.SetBackgroundColor(editorView.gls.GetBackgroundColor());
		view.FrameModelPoints(session.Result());
		target = Solid("target", session.Result(), faces, {.92f, .62f, .28f});
		PreviewResult();
	}
	else
		view.RenderOneFrame();
}

void ShrinkwrapDialog::PointsOverlay(const std::string& name, const Points& points, Vector3 color, int level) {
	auto m = view.GetOverlay(name);
	if (points.empty()) {
		if (m)
			m->bVisible = false;
		return;
	}
	if (!m || m->nVerts != int(points.size())) {
		m = new Mesh();
		m->shapeName = name;
		m->nVerts = int(points.size());
		m->verts = std::make_unique<Vector3[]>(m->nVerts);
		m->rendermode = Mesh::RenderMode::UnlitPoints;
		m->material = view.GetPrimitiveMaterial();
		m->bPrimitive = true;
		m->overlayLayer = level;
		view.AddOverlay(m);
	}
	m->bVisible = true;
	m->color = color;
	std::copy(points.begin(), points.end(), m->verts.get());
	if (!m->HasBuffers())
		m->CreateBuffers();
	else
		m->QueueUpdate(Mesh::UpdateType::Position);
}

void ShrinkwrapDialog::Draw() {
	if (!target || !view.SetContext())
		return;
	Points marks, contacts;
	if (showRegions->IsChecked() && region->GetSelection() > 0)
		for (auto i : session.regions[region->GetSelection() - 1].indices)
			marks.push_back(session.Result()[i]);
	PointsOverlay("pins", marks, {1, .18f, .5f}, 1);
	marks.clear();
	if (showSections->IsChecked())
		for (auto& row : session.sections) {
			marks.push_back(session.Result()[row.left]);
			marks.push_back(session.Result()[row.right]);
			contacts.push_back(session.Result()[row.contact]);
		}
	PointsOverlay("width", marks, {.45f, 1, .12f}, 2);
	PointsOverlay("contact", contacts, {.96f, .95f, .2f}, 3);
	auto wire = view.GetOverlay("wire");
	const auto& points = session.cage.Controls();
	if (!wire) {
		Mesh temp;
		temp.nVerts = int(points.size());
		temp.verts = std::make_unique<Vector3[]>(points.size());
		std::vector<nifly::Edge> edges;
		auto n = session.grid.count;
		for (int w = 0; w < n[2]; ++w)
			for (int v = 0; v < n[1]; ++v)
				for (int u = 0; u < n[0]; ++u) {
					auto i = session.cage.Index(u, v, w);
					for (auto j : {session.cage.Index(u + 1, v, w), session.cage.Index(u, v + 1, w), session.cage.Index(u, v, w + 1)})
						if (j < points.size())
							edges.emplace_back(uint16_t(i), uint16_t(j));
				}
		wire = view.AddVisEdges(&temp, edges, "wire", {.04f, .38f, .52f});
	}
	wire->bVisible = showCage->IsChecked();
	Points all, active, highlight;
	if (wire->bVisible) {
		for (size_t i = 0; i < points.size(); ++i)
			all.push_back(wire->verts[i] = World(points[i]));
		wire->QueueUpdate(Mesh::UpdateType::Position);
		for (auto i : selected)
			active.push_back(all[i]);
		if (hover >= 0)
			highlight.push_back(all[hover]);
	}
	PointsOverlay("points", all, {0, 1, 1}, 4);
	PointsOverlay("selected", active, {1, .35f, .03f}, 5);
	PointsOverlay("hover", highlight, {1, 1, 1}, 6);
	if (!dragging)
		Gizmo();
	view.RenderOneFrame();
}

void ShrinkwrapDialog::Gizmo() {
	for (int k = 0; k < 3; ++k)
		if (auto m = view.GetOverlay("axis" + std::to_string(k)))
			m->bVisible = false;
	if (selected.empty() || !showCage->IsChecked())
		return;
	auto previous = pivot;
	pivot = {};
	for (auto i : selected)
		pivot += World(session.cage.Controls()[i]) / float(selected.size());
	auto basis = localAxes->IsChecked() ? session.grid.rotation.Transpose() : Matrix3{};
	auto oldSize = handleSize;
	frame = {basis[0], basis[1], basis[2]};
	handleSize = std::max(.01f, std::abs(view.GetCamera().camPos.z) * .14f);
	int type = operation->GetSelection();
	bool reuse = handleType == type && localHandles == localAxes->IsChecked() && previous == pivot && oldSize == handleSize;
	localHandles = localAxes->IsChecked();
	for (int k = 0; k < 3; k++) {
		auto name = "axis" + std::to_string(k);
		auto m = view.GetOverlay(name);
		if (m && reuse) {
			m->bVisible = true;
			continue;
		}
		if (m && handleType != type)
			view.DeleteOverlay(m);
		Vector3 color;
		color[k] = 1;
		auto d = basis[k];
		if (type == 0)
			m = view.AddVis3dArrow(pivot, d, .025f * handleSize, .09f * handleSize, handleSize, color, name);
		else if (type == 1)
			m = view.AddVis3dRing(pivot, d, handleSize, .03f * handleSize, color, name);
		else
			m = view.AddVis3dCube(pivot + d * handleSize, d, .12f * handleSize, color, name);
		m->bVisible = true;
		m->overlayLayer = 7;
		m->CreateBVH();
	}
	handleType = type;
}

int ShrinkwrapDialog::Hit(wxPoint pos) {
	int nearest = -1;
	float best = 81, depth = 2;
	if (showCage->IsChecked())
		for (size_t i = 0; i < session.cage.Controls().size(); ++i) {
			float x, y, z;
			if (!view.ProjectPointToViewport(World(session.cage.Controls()[i]), x, y, &z) || z < -1 || z > 1)
				continue;
			float d = (x - pos.x) * (x - pos.x) + (y - pos.y) * (y - pos.y);
			if (d < best || (d == best && z < depth)) {
				best = d;
				depth = z;
				nearest = int(i);
			}
		}
	return nearest;
}

void ShrinkwrapDialog::Down(wxMouseEvent& e) {
	if (!target || dragging || !showCage->IsChecked())
		return;
	canvas->SetFocus();
	Vector3 hit, normal;
	Mesh* m = nullptr;
	if (!selected.empty() && !e.ShiftDown() && !e.ControlDown() && view.CollideOverlay(e.GetX(), e.GetY(), hit, normal, &m) && m && m->shapeName.find("axis") == 0) {
		// Run the existing transform brush only on selected lattice controls.
		int k = m->shapeName.back() - '0';
		pick = {};
		pick.center = pivot;
		pick.view[k] = 1;
		auto d = frame.ToModel(pick.view);
		Vector3 ray, nearPoint;
		view.GetPickRay(e.GetX(), e.GetY(), nullptr, ray, nearPoint);
		int type = operation->GetSelection();
		pick.normal = type == 1 ? d : ray - d * ray.dot(d);
		if (pick.normal.length() < .0001f)
			return;
		pick.normal.Normalize();
		if (!view.CollidePlane(e.GetX(), e.GetY(), pick.origin, pick.normal, pivot.dot(pick.normal)))
			return;
		before = session.cage.Controls();
		handles.nVerts = int(selected.size());
		handles.verts = std::make_unique<Vector3[]>(handles.nVerts);
		for (size_t i = 0; i < selected.size(); ++i)
			handles.verts[i] = before[selected[i]];
		handles.SetXformMeshToModel({session.grid.center, session.grid.rotation, 1});
		brush.ConfigureManualPivot();
		brush.SetFrame(frame, true);
		brush.SetXFormType(type);
		brush.setStrength(1);
		stroke.usss.clear();
		stroke.usss.emplace_back();
		brush.strokeInit({&handles}, pick, stroke);
		dragging = true;
		canvas->CaptureMouse();
		return;
	}
	int i = Hit(e.GetPosition());
	if (!e.ShiftDown() && !e.ControlDown())
		selected.clear();
	if (i >= 0) {
		auto it = std::find(selected.begin(), selected.end(), size_t(i));
		if (it == selected.end())
			selected.push_back(i);
		else if (e.ControlDown())
			selected.erase(it);
	}
	hover = -1;
	Draw();
}

void ShrinkwrapDialog::Motion(wxMouseEvent& e) {
	if (!target)
		return;
	auto pos = e.GetPosition(), delta = pos - last;
	last = pos;
	if (dragging) {
		auto current = pick;
		if (!view.CollidePlane(pos.x, pos.y, current.origin, pick.normal, pivot.dot(pick.normal)))
			return;
		// TB_XForm uses ten model units for a full scale increment.
		if (operation->GetSelection() == 2)
			current.origin = pick.origin + (current.origin - pick.origin) * (10.f / handleSize);
		brush.brushAction(&handles, current, nullptr, 0, stroke.usss.front());
		Points moved = before;
		for (size_t i = 0; i < selected.size(); ++i)
			moved[selected[i]] = handles.verts[i];
		if (session.cage.SetControls(moved))
			PreviewResult();
		else
			ErrorText(_("Invalid control position."));
		return;
	}
	if (e.RightIsDown()) {
		view.TurnTableCamera(delta.x);
		view.PitchCamera(delta.y);
	}
	else if (e.MiddleIsDown())
		view.PanCamera(delta.x, delta.y);
	else {
		int i = Hit(pos);
		if (i == hover)
			return;
		hover = i;
	}
	Draw();
}

void ShrinkwrapDialog::Finish(bool cancel) {
	if (!dragging)
		return;
	dragging = false;
	if (canvas->HasCapture())
		canvas->ReleaseMouse();
	brush.strokeEnd(&handles, stroke.usss.front());
	if (cancel)
		session.cage.SetControls(before);
	PreviewResult();
}

bool ShrinkwrapDialog::Changes(Mesh& mesh, UndoStateShape& change) {
	return session.Changes(mesh, faces, change);
}
} // namespace

void OutfitStudioFrame::OnAdaptiveShrinkwrap(wxCommandEvent&) {
	CloseBrushSettings();
	if (!ShapeSelectionCheck())
		return;
	if (editor.bEditSlider || project->bPose || !GetBusyReason().empty()) {
		wxMessageBox(_("Finish editing or playback and leave slider and pose modes first."), _("Adaptive Shrinkwrap"), wxOK, this);
		return;
	}
	if (!CheckEditableState(true))
		return;
	auto name = activeItem->GetShape()->name.get();
	auto mesh = glView->GetMesh(name);
	if (!mesh || mesh->nVerts <= 0 || mesh->nTris <= 0 || !mesh->verts || !mesh->tris) {
		wxMessageBox(_("Select a shape with triangles."), _("Adaptive Shrinkwrap"), wxOK, this);
		return;
	}
	auto state = std::make_unique<UndoStateProject>();
	auto& shape = state->usss.emplace_back();
	{
		ShrinkwrapDialog dialog(this, *glView, *mesh);
		if (dialog.ShowModal() != wxID_OK)
			return;
		if (glView->GetMesh(name) != mesh || editor.bEditSlider || project->bPose || !project->AllSlidersZero() || !dialog.Changes(*mesh, shape)) {
			wxMessageBox(_("The target changed or the result is invalid."), _("Adaptive Shrinkwrap"), wxOK, this);
			return;
		}
	}
	if (shape.pointStartState.empty())
		return;
	glView->ApplyUndoState(glView->GetUndoHistory()->PushState(std::move(state)), false);
	UpdateUndoTools();
	SetPendingChanges();
}
