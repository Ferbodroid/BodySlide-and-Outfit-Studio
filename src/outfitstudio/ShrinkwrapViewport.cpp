/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

// Drawing, picking and input for the Shrinkwrap preview.
#include "AdaptiveShrinkwrapDialog.h"

#include <cmath>
#include <numeric>

namespace AdaptiveShrinkwrap {

void ShrinkwrapDialog::DrawGroups() {
	Points points, assigned, active, highlight;
	const auto pending = boxing ? BoxSelection() : VertexGroup{};
	const auto& selection = boxing ? pending : vertices;
	if (Picking()) {
		for (size_t i = 0; i < batch.Source(0).vertices.size(); ++i)
			if (pattern->Primary(i))
				points.push_back(target->verts[i]);
		for (const auto& members : groups)
			for (auto i : members)
				if (pattern->Primary(i))
					assigned.push_back(target->verts[i]);
		if (hover >= 0)
			highlight.push_back(target->verts[hover]);
	}
	else if (hover >= 0 && hover != group->GetSelection() - 1 && size_t(hover) < groups.size()) {
		for (auto i : groups[hover])
			if (pattern->Primary(i))
				highlight.push_back(target->verts[i]);
	}
	for (auto i : selection)
		active.push_back(target->verts[i]);
	PointsOverlay("vertices", points, {0, 1, 1}, 5);
	PointsOverlay("grouped", assigned, {.1f, .9f, .3f}, 6);
	PointsOverlay("active", active, {1, .32f, .05f}, 7);
	PointsOverlay("hover", highlight, {1, 1, 1}, 8);
	auto label = wxString::Format(_("Groups: %zu   Selected: %zu"), groups.size(), selection.size());
	if (selectionLabel->GetLabel() != label)
		selectionLabel->SetLabel(label);
	BoxOutline();
}

// Reference display is independent of the active evaluator and its last result.
void ShrinkwrapDialog::ShowSurfaces() {
	if (!target)
		return;
	int id = body->GetSelection(), ref = AttachmentControls() ? reference->GetSelection() : 0;
	bool separate = ref > 0 && ref != id;
	if (showReference->IsShown() != separate) {
		showReference->Show(separate);
		panel->Layout();
		panel->FitInside();
	}
	showSurface->Enable(id > 0);
	transparent->Enable(id > 0 && showSurface->IsChecked());
	auto visible = VisibleSurfaces(id, ref, showSurface->IsChecked(), showReference->IsChecked());
	auto display = [&](const char* name, int index, bool show, int& cached, Vector3 color, float opacity) {
		auto m = view.GetMesh(name);
		if (m)
			m->bVisible = false;
		if (!show)
			return;
		if (!m || cached != index) {
			auto mesh = editorView.GetMesh(names[index - 1]);
			if (!mesh)
				return;
			auto s = ReadReference(*mesh, index);
			if (s.faces.empty() || std::any_of(s.faces.begin(), s.faces.end(), [&](auto face) { return std::max({face.p1, face.p2, face.p3}) >= s.vertices.size(); }))
				return;
			m = Solid(name, s.vertices, s.faces, color);
			cached = index;
		}
		m->prop.alpha = opacity;
		m->bVisible = true;
	};
	display("projection", id, visible.projection, displayed, {.49f, .52f, .55f}, transparent->IsChecked() ? .5f : 1.f);
	display("attachment", ref, visible.attachment, displayedReference, {.46f, .55f, .69f}, 1.f);
}

void ShrinkwrapDialog::Frame() {
	auto sz = canvas->GetClientSize();
	if (sz.x <= 0 || sz.y <= 0)
		return;
	view.SetSize(sz.x, sz.y);
	Points points;
	for (auto m : previews)
		points.insert(points.end(), m->verts.get(), m->verts.get() + m->nVerts);
	if (CageVisible())
		for (auto p : session.cage.Controls())
			points.push_back(World(p));
	FrameTarget(view, points, sz.x, sz.y);
	fitted = true;
}

void ShrinkwrapDialog::NavigationEnd() {
	navigation = wxMOUSE_BTN_NONE;
	if (canvas->HasCapture())
		canvas->ReleaseMouse();
}

void ShrinkwrapDialog::Key(wxKeyEvent& e) {
	const int key = e.GetKeyCode();
	const int mods = e.GetModifiers();
	if (key == WXK_F1 && mods == wxMOD_NONE) {
		if (!canvas->HasCapture() && !e.IsAutoRepeat())
			ShowHelp();
		return;
	}
	if (key == WXK_ESCAPE) {
		// Holding Escape after dismissing help or a drag must not cancel the entire tool.
		if (e.IsAutoRepeat())
			return;
		if (selecting)
			EndSelection(true);
		else if (dragging)
			Finish(true);
		else if (navigation != wxMOUSE_BTN_NONE)
			NavigationEnd();
		else if (boxTool)
			SetBoxTool(false);
		else if (Picking()) {
			pickVertices->SetValue(false);
			ConfigureMode();
		}
		else
			EndModal(wxID_CANCEL);
		return;
	}
	// Let controls process their normal key events without forwarding the hook to the application.
	if (!target || !canvas->HasFocus() || selecting || dragging || navigation != wxMOUSE_BTN_NONE)
		return e.DoAllowNextEvent();
	if (key == 'W' && mods == wxMOD_NONE) {
		wireframe->SetValue(!wireframe->IsChecked());
		Draw();
	}
	else if ((key == WXK_NUMPAD5 && mods == wxMOD_NONE)
			 || ((key == WXK_NUMPAD1 || key == WXK_NUMPAD3 || key == WXK_NUMPAD7) && (mods == wxMOD_NONE || mods == wxMOD_CONTROL))) {
		if (key == WXK_NUMPAD5)
			view.SetPerspective(!view.perspective);
		else {
			bool reverse = e.ControlDown();
			if (key == WXK_NUMPAD1)
				view.SetViewPreset(reverse ? "back" : "front");
			else if (key == WXK_NUMPAD3)
				view.SetViewPreset(reverse ? "left" : "right");
			else
				view.SetViewPreset(reverse ? "bottom" : "top");
			view.SetPerspective(false);
		}
		hover = -1;
		Frame();
		Draw();
	}
	else if (Picking()) {
		if (key == 'L' && (mods == wxMOD_NONE || mods == wxMOD_SHIFT) && hover >= 0) {
			auto linked = pattern->Linked({size_t(hover)});
			vertices = SelectControls(vertices, linked, e.ShiftDown() ? Selection::Subtract : Selection::Add, batch.Source(0).vertices.size());
		}
		else if (key == 'A' && (mods == wxMOD_NONE || mods == wxMOD_ALT)) {
			vertices.clear();
			if (!e.AltDown())
				for (size_t i = 0; i < batch.Source(0).vertices.size(); ++i)
					if (pattern->Primary(i))
						vertices.push_back(i);
		}
		else
			return e.DoAllowNextEvent();
		VertexSelectionChanged();
		Draw();
	}
	else if (!CageVisible())
		e.DoAllowNextEvent();
	else if (key == WXK_TAB && mods == wxMOD_NONE && !selected.empty()) {
		auto points = ScreenPoints();
		for (auto& point : points)
			if (point.index == selected.back()) {
				int hit = PickControl(points, std::lround(point.x), std::lround(point.y), FromDIP(9), int(point.index));
				SelectControl(selected, hit, false, false);
				hover = -1;
				Draw();
				break;
			}
	}
	else if (key == 'A' && (mods == wxMOD_NONE || mods == wxMOD_ALT)) {
		if (e.AltDown()) {
			selected.clear();
			Draw();
		}
		else
			SelectAll(Selection::Replace);
	}
	else if (key == 'I' && mods == wxMOD_CONTROL)
		SelectAll(Selection::Invert);
	else if ((key == WXK_NUMPAD_ADD || key == WXK_NUMPAD_SUBTRACT) && mods == wxMOD_CONTROL) {
		SelectRing(selected, session.cage, session.grid, key == WXK_NUMPAD_ADD);
		Draw();
	}
	else if (key == 'B' && mods == wxMOD_NONE && !e.IsAutoRepeat())
		SetBoxTool(!boxTool);
	else if (((key == 'Z' || key == 'Y') && mods == wxMOD_CONTROL) || (key == 'Z' && mods == (wxMOD_CONTROL | wxMOD_SHIFT))) {
		if (history.Step(session.cage, key == 'Y' || e.ShiftDown()))
			PreviewResult();
	}
	else
		e.DoAllowNextEvent();
}

int ShrinkwrapDialog::GroupAt(wxPoint pos, bool cycle) const {
	if (groups.empty())
		return -1;
	std::vector<ScreenControl> points(target->nVerts);
	for (int i = 0; i < target->nVerts; ++i) {
		auto& p = points[i];
		p.index = SIZE_MAX;
		if (!view.ProjectPointToViewport(target->verts[i], p.x, p.y, &p.depth))
			p.depth = 2;
	}
	for (size_t g = 0; g < groups.size(); ++g)
		for (auto i : groups[g])
			points[i].index = g;
	return PickVertexGroup(points, faces, groups.size(), pos.x, pos.y, FromDIP(9), cycle ? group->GetSelection() - 1 : -1);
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
	if (!IsShownOnScreen() || canvas->GetClientSize().x <= 0 || canvas->GetClientSize().y <= 0)
		return;
	if (!target) {
		if (!context->IsOK() || !canvas->SetCurrent(*context))
			return ErrorText(_("Unable to start the OpenGL preview."));
		view.Initialize(canvas, context.get());
		auto sz = canvas->GetClientSize();
		view.SetStartingView({0, 0, -10}, {15, 0, 0}, sz.x, sz.y);
		view.SetBackgroundColor(editorView.gls.GetBackgroundColor());
		view.SetWireColor(editorView.gls.GetWireColor());
		for (size_t i = 0; i < batch.Size(); ++i) {
			const auto& s = batch.Source(i);
			auto preview = Solid("target" + std::to_string(i), s.vertices, s.faces, {.92f, .62f, .28f});
			preview->rendermode = Mesh::RenderMode::Normal;
			previews.push_back(preview);
		}
		target = previews.front();
		if (Direct() || !session.cage.Rest().empty())
			PreviewResult();
		else
			Place(batch.Source(0).vertices);
		Frame();
		Draw();
	}
	else
		Draw();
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

// Each adjacent pair is one line. Reuse the edge buffer until the row count changes.
void ShrinkwrapDialog::Segments(const std::string& name, const Points& ends, Vector3 color) {
	auto m = view.GetOverlay(name);
	if (ends.empty()) {
		if (m)
			m->bVisible = false;
		return;
	}
	if (!m || m->nVerts != int(ends.size())) {
		Mesh temp;
		temp.nVerts = int(ends.size());
		temp.verts = std::make_unique<Vector3[]>(ends.size());
		std::vector<nifly::Edge> edges;
		for (size_t i = 0; i < ends.size(); i += 2)
			edges.emplace_back(uint16_t(i), uint16_t(i + 1));
		m = view.AddVisEdges(&temp, edges, name, color);
	}
	m->overlayLayer = 2;
	m->color = color;
	m->bVisible = true;
	std::copy(ends.begin(), ends.end(), m->verts.get());
	m->QueueUpdate(Mesh::UpdateType::Position);
}

void ShrinkwrapDialog::Guides() {
	const auto& result = target->verts;
	Points bars, path, contacts;
	if (ModeSelected() == ToolMode::Sections && validSections && showSections->IsChecked()) {
		for (auto& row : session.sections) {
			bars.push_back(result[row.left]);
			bars.push_back(result[row.right]);
			if (!contacts.empty()) {
				path.push_back(contacts.back());
				path.push_back(result[row.contact]);
			}
			contacts.push_back(result[row.contact]);
		}
	}
	Segments("bars", bars, {.22f, .95f, .3f});
	Segments("path", path, {1, .75f, 0});
	PointsOverlay("contact", contacts, {1, .9f, 0}, 3);
	PointsOverlay("start", contacts.empty() ? Points{} : Points{contacts.front()}, {1, 1, 1}, 4);
	PointsOverlay("end", contacts.empty() ? Points{} : Points{contacts.back()}, {1, .15f, .55f}, 4);

	const auto& g = session.grid;
	const auto basis = g.rotation.Transpose();
	// Anchor the local compass in the viewport so zooming into one row
	// cannot push it off screen. Its arrows use the actual cage basis.
	auto sz = canvas->GetClientSize();
	if (sz.x <= 0 || sz.y <= 0)
		return;
	glm::mat4 projection, model;
	view.ComputeCameraMatrices(float(sz.x) / sz.y, projection, model);
	float length;
	auto origin = CompassOrigin(projection, model, std::abs(view.camPos.z), length);
	int sideId = contact->GetSelection();
	int focus = emphasis == 0 ? layer->GetSelection() : emphasis == 1 ? along->GetSelection() : sideId / 2;
	for (int k = 0; k < 3; k++) {
		Points arrow;
		if (showCage->IsChecked()) {
			auto d = basis[k] * (length * (k == focus ? 1.5f : 1.f));
			auto tip = origin + d;
			arrow = {origin, tip};
			for (int j : {1, 2})
				for (float sign : {-1.f, 1.f}) {
					arrow.push_back(tip);
					arrow.push_back(tip - d * .2f + basis[(k + j) % 3] * (sign * .08f * length));
				}
		}
		Vector3 color(.08f, .08f, .08f);
		color[k] = 1;
		Segments("local" + std::to_string(k), arrow, color);
	}
	Points toward;
	if (!contacts.empty()) {
		auto start = contacts[contacts.size() / 2];
		auto d = basis[sideId / 2] * (sideId % 2 ? length : -length);
		auto w = basis[along->GetSelection()] * (length * .1f);
		toward = {start, start + d, start + d, start + d * .75f + w, start + d, start + d * .75f - w};
	}
	Segments("toward", toward, {1, .75f, 0});
}

void ShrinkwrapDialog::CastGuide() {
	const auto origin = Direct() ? view.camRotOffset - view.camOffset : session.grid.center;
	float length = .08f * std::abs(view.camPos.z);
	Points rays;
	auto mode = DirectionMode();
	if (UsesVector(mode)) {
		Vector3 d;
		for (int k = 0; k < 3; ++k)
			d[k] = axis[k]->GetValue();
		if (mode == Direction::Lattice)
			d = session.grid.rotation * d;
		if (d.length() > 0) {
			d.Normalize();
			auto w = FrameFromNormal(d).x * (.10f * length);
			for (int sign : {1, -1}) {
				if ((sign == 1 && cast->GetSelection() == 1) || (sign == -1 && cast->GetSelection() == 0))
					continue;
				auto tip = origin + d * (length * sign);
				auto base = tip - d * (length * sign * .25f);
				rays.insert(rays.end(), {origin, tip, tip, base + w, tip, base - w});
			}
		}
	}
	Segments("cast", rays, {.8f, .2f, 1});
}

void ShrinkwrapDialog::Draw() {
	if (!target || canvas->GetClientSize().x <= 0 || canvas->GetClientSize().y <= 0 || !view.SetContext())
		return;
	view.SetWireframe(wireframe->IsChecked());
	CastGuide();
	if (GroupMode())
		DrawGroups();
	if (Direct() && !GroupMode()) {
		view.RenderOneFrame();
		return;
	}
	Points marks;
	if (showRegions->IsChecked() && region->GetSelection() > 0 && (!GroupMode() || includeAttachments->IsChecked()))
		for (auto i : session.regions[region->GetSelection() - 1].indices)
			marks.push_back(target->verts[i]);
	PointsOverlay("pins", marks, {1, .18f, .5f}, 1);
	if (!CageMode()) {
		view.RenderOneFrame();
		return;
	}
	Guides();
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
	auto pending = boxing ? BoxSelection() : std::vector<size_t>{};
	const auto& selection = boxing ? pending : selected;
	if (wire->bVisible) {
		for (size_t i = 0; i < points.size(); ++i)
			all.push_back(wire->verts[i] = World(points[i]));
		wire->QueueUpdate(Mesh::UpdateType::Position);
		for (auto i : selection)
			active.push_back(all[i]);
		if (!selecting && hover >= 0)
			highlight.push_back(all[hover]);
	}
	PointsOverlay("points", all, {0, 1, 1}, 8);
	PointsOverlay("selected", active, {1, .35f, .03f}, 10);
	bool onSelection = hover >= 0 && std::find(selected.begin(), selected.end(), size_t(hover)) != selected.end();
	PointsOverlay("hover", highlight, onSelection ? Vector3(1, .65f, .1f) : Vector3(1, 1, 1), 9);
	auto label = wxString::Format(_("Selected: %d"), int(selection.size()));
	if (!selection.empty()) {
		auto uvw = ControlUVW(selection.back(), session.grid);
		label += wxString::Format("   U %d  V %d  W %d", int(uvw[0] + 1), int(uvw[1] + 1), int(uvw[2] + 1));
	}
	if (selectionLabel->GetLabel() != label)
		selectionLabel->SetLabel(label);
	addCage->Enable(!selected.empty());
	if (!dragging)
		Gizmo();
	BoxOutline();
	view.RenderOneFrame();
}

void ShrinkwrapDialog::Gizmo() {
	for (int k = 0; k < 3; ++k)
		if (auto m = view.GetOverlay("axis" + std::to_string(k)))
			m->bVisible = false;
	if (boxing || selected.empty() || !CageVisible())
		return;
	auto previous = pivot;
	pivot = {};
	for (auto i : selected)
		pivot += World(session.cage.Controls()[i]) / float(selected.size());
	auto basis = localAxes->IsChecked() ? session.grid.rotation.Transpose() : Matrix3{};
	auto oldSize = handleSize;
	frame = {basis[0], basis[1], basis[2]};
	handleSize = std::max(.00001f, std::abs(view.GetCamera().camPos.z) * .14f);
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
		m->prop.alpha = .6f;
		m->overlayLayer = 7;
		m->CreateBVH();
	}
	handleType = type;
}

std::vector<ScreenControl> ShrinkwrapDialog::ScreenPoints() {
	std::vector<ScreenControl> points;
	const auto& controls = Picking() ? batch.Source(0).vertices : session.cage.Controls();
	points.reserve(controls.size());
	for (size_t i = 0; i < controls.size(); ++i) {
		float x, y, z;
		if (Picking() && !pattern->Primary(i))
			continue;
		if (view.ProjectPointToViewport(Picking() ? controls[i] : World(controls[i]), x, y, &z) && z >= -1 && z <= 1)
			points.push_back({i, x, y, z});
	}
	return points;
}

int ShrinkwrapDialog::Hit(wxPoint pos, int after) {
	if (!Picking() && !CageVisible())
		return -1;
	return PickControl(ScreenPoints(), pos.x, pos.y, FromDIP(9), after);
}

void ShrinkwrapDialog::SetBoxTool(bool active) {
	boxTool = active;
	canvas->SetCursor(wxCursor(active ? wxCURSOR_CROSS : wxCURSOR_ARROW));
}

void ShrinkwrapDialog::SelectAll(Selection mode) {
	auto count = session.cage.Controls().size();
	std::vector<size_t> all(count);
	std::iota(all.begin(), all.end(), size_t(0));
	selected = SelectControls(selected, all, mode, count);
	Draw();
}

std::vector<size_t> ShrinkwrapDialog::BoxSelection() {
	auto hits = BoxHits(ScreenPoints(), anchor.x, anchor.y, last.x, last.y);
	auto count = Picking() ? batch.Source(0).vertices.size() : session.cage.Controls().size();
	return SelectControls(SelectionPoints(), hits, BoxMode(addSelection, subtractSelection), count);
}

void ShrinkwrapDialog::BoxOutline() {
	Points edges;
	if (boxing) {
		// Draw in the same GL overlay pass as the points. Unproject to a
		// constant depth to keep the rectangle fixed in viewport pixels.
		auto size = canvas->GetClientSize();
		glm::mat4 projection, model;
		view.ComputeCameraMatrices(float(size.x) / size.y, projection, model);
		auto inverse = glm::inverse(projection * model);
		auto corner = [&](int x, int y) {
			auto p = inverse * glm::vec4(2.f * x / size.x - 1, 1 - 2.f * y / size.y, .9f, 1.f);
			return Vector3(p.x, p.y, p.z) / p.w;
		};
		auto a = corner(anchor.x, anchor.y), b = corner(last.x, anchor.y);
		auto c = corner(last.x, last.y), d = corner(anchor.x, last.y);
		edges = {a, b, b, c, c, d, d, a};
	}
	Vector3 color = addSelection ? Vector3(.1f, .8f, .25f) : Vector3(1, 1, 1);
	Segments("box", edges, subtractSelection ? Vector3(1, .35f, .2f) : color);
	if (auto box = view.GetOverlay("box"))
		box->overlayLayer = 11;
}

void ShrinkwrapDialog::EndSelection(bool cancel) {
	if (!selecting)
		return;
	if (!cancel) {
		if (boxing)
			SelectionPoints() = BoxSelection();
		else
			SelectControl(SelectionPoints(), pressed, addSelection, subtractSelection);
		if (Picking())
			VertexSelectionChanged();
	}
	selecting = boxing = false;
	SetBoxTool(false);
	if (canvas->HasCapture())
		canvas->ReleaseMouse();
	Draw();
}

void ShrinkwrapDialog::Down(wxMouseEvent& e) {
	if (!target || dragging || selecting || navigation != wxMOUSE_BTN_NONE)
		return;
	canvas->SetFocus();
	if (GroupMode() && !Picking()) {
		int hit = GroupAt(e.GetPosition(), e.AltDown() || wxGetKeyState(WXK_ALT));
		hover = -1;
		group->SetSelection(hit + 1);
		ChooseGroup();
		return ShowSelection();
	}
	if (!Picking() && (!CageVisible() || session.cage.Controls().empty()))
		return;
	const bool ctrl = e.ControlDown() || wxGetKeyState(WXK_CONTROL);
	const bool shift = e.ShiftDown() || wxGetKeyState(WXK_SHIFT);
	const bool alt = e.AltDown() || wxGetKeyState(WXK_ALT);
	int after = alt && !SelectionPoints().empty() ? int(SelectionPoints().back()) : -1;
	int i = Hit(e.GetPosition(), after);
	Vector3 hit, normal;
	Mesh* m = nullptr;
	if (!Picking() && !boxTool && !alt && i < 0 && !selected.empty() && !shift && !ctrl
		&& view.CollideOverlay(e.GetX(), e.GetY(), hit, normal, &m) && m && m->shapeName.find("axis") == 0) {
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
	// Delay replacement until release. Escape and capture loss leave the
	// original selection intact, even if the drag began over a control.
	selecting = true;
	anchor = last = e.GetPosition();
	addSelection = shift;
	subtractSelection = ctrl;
	pressed = i;
	hover = -1;
	canvas->CaptureMouse();
}

void ShrinkwrapDialog::Motion(wxMouseEvent& e) {
	if (!target)
		return;
	auto pos = e.GetPosition(), delta = pos - last;
	last = pos;
	if (selecting) {
		if (!e.LeftIsDown())
			return EndSelection(true);
		if (boxing || std::max(std::abs(last.x - anchor.x), std::abs(last.y - anchor.y)) >= FromDIP(4)) {
			boxing = true;
			Draw();
		}
		return;
	}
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
	if (navigation != wxMOUSE_BTN_NONE) {
		if ((navigation == wxMOUSE_BTN_RIGHT && !e.RightIsDown()) || (navigation == wxMOUSE_BTN_MIDDLE && !e.MiddleIsDown()))
			return NavigationEnd();
		fitted = false;
		hover = -1;
		if (navigation == wxMOUSE_BTN_RIGHT && !e.ShiftDown()) {
			view.TurnTableCamera(delta.x);
			view.PitchCamera(delta.y);
		}
		else if (navigation == wxMOUSE_BTN_MIDDLE && e.ShiftDown())
			ZoomTarget(view, delta.y, false);
		else
			view.PanCamera(delta.x, delta.y);
	}
	else {
		int i = GroupMode() && !Picking() ? GroupAt(pos, false) : Hit(pos);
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
	else
		history.Record(before, session.cage.Controls());
	PreviewResult();
}

} // namespace AdaptiveShrinkwrap
